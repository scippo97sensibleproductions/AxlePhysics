using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Overlap queries against balls, a big containing box, a compound, a mesh and rotated query shapes.</summary>
public sealed unsafe class OverlapQueriesTests
{
    static int Query(WorldContext ctx, Vector3 center, float radius, QueryFilter filter, ColliderId[] buffer)
        => OverlapQueries.Sphere(ctx, center, radius, filter, buffer);

    static void AssertSameIds(ColliderId[] actual, int count, params ColliderId[] expected)
    {
        Assert.Equal(expected.Length, count);
        Assert.Equal(expected.OrderBy(id => id.Value).ToArray(), actual.Take(count).OrderBy(id => id.Value).ToArray());
    }

    [Fact]
    public void SphereFindsThreeOfFourBalls()
    {
        using var w = new TestWorld(0);
        w.Ball(new(1), 0.5f, new(-1, 0, 0), BodyKind.Static);
        w.Ball(new(2), 0.5f, new(1, 0, 0), BodyKind.Static);
        w.Ball(new(3), 0.5f, new(3, 0, 0), BodyKind.Static);
        w.Ball(new(4), 0.5f, new(10, 0, 0), BodyKind.Static);

        var buffer = new ColliderId[8];
        int n = Query(w.Context, new(1, 0, 0), 1.6f, QueryFilter.Everything, buffer);

        // Ball 2 is inside the query sphere and balls 1 and 3 touch it; ball 4 is 9 away.
        AssertSameIds(buffer, n, new ColliderId(1), new ColliderId(2), new ColliderId(3));
    }

    [Fact]
    public void SphereFullyInsideBigBoxFindsIt()
    {
        using var w = new TestWorld(0);
        w.Box(new(7), new(10, 10, 10), Vector3.Zero, BodyKind.Static);

        var buffer = new ColliderId[4];
        int n = Query(w.Context, Vector3.Zero, 0.5f, QueryFilter.Everything, buffer);

        AssertSameIds(buffer, n, new ColliderId(7));
    }

    [Fact]
    public void CompoundWithTwoTouchedPartsGivesTwoIds()
    {
        using var w = new TestWorld(0);
        var s0 = JoltPhysics.SphereShape_Create(1f);
        var s1 = JoltPhysics.SphereShape_Create(1f);
        var parts = new[]
        {
            new CompoundPart { Shape = s0, Position = new(-3, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = s1, Position = new(3, 0, 0), Rotation = Quaternion.Identity },
        };
        BodyShape shape = CompoundBuilder.Build(parts);
        BodyId body = w.Add(new(10), shape.Root, Vector3.Zero, BodyKind.Static);
        w.Context.Colliders.Set(body, shape.Compound, new[] { new ColliderId(10), new ColliderId(11) });

        var buffer = new ColliderId[8];
        int n = Query(w.Context, Vector3.Zero, 2.5f, QueryFilter.Everything, buffer);

        // The query sphere reaches x in [-2.5, 2.5]; each part sphere spans three units, so both touch it.
        AssertSameIds(buffer, n, new ColliderId(10), new ColliderId(11));
        JoltPhysics.Shape_Release(s0);
        JoltPhysics.Shape_Release(s1);
    }

    [Fact]
    public void TwoTrianglesOfOneMeshGiveOneId()
    {
        using var w = new TestWorld(0);
        var vertices = new[]
        {
            new Vector3(-2, 0, -2), new Vector3(2, 0, -2), new Vector3(2, 0, 2), new Vector3(-2, 0, 2),
        };
        int[] indices = { 0, 2, 1, 0, 3, 2 };
        IntPtr mesh = MeshShapes.Mesh(vertices, indices, Vector3.One);
        w.Add(new(9), mesh, Vector3.Zero, BodyKind.Static);

        var buffer = new ColliderId[8];
        int n = Query(w.Context, new(0, 0.25f, 0), 0.6f, QueryFilter.Everything, buffer);

        // The query sphere sits on the shared diagonal and touches both triangles.
        AssertSameIds(buffer, n, new ColliderId(9));
        JoltPhysics.Shape_Release(mesh);
    }

    [Fact]
    public void FullBufferStopsAtCapacity()
    {
        using var w = new TestWorld(0);
        w.Ball(new(1), 0.5f, new(-1, 0, 0), BodyKind.Static);
        w.Ball(new(2), 0.5f, new(1, 0, 0), BodyKind.Static);
        w.Ball(new(3), 0.5f, new(3, 0, 0), BodyKind.Static);

        var buffer = new ColliderId[2];
        int n = Query(w.Context, new(1, 0, 0), 1.6f, QueryFilter.Everything, buffer);

        Assert.Equal(2, n);
        Assert.Equal(2, buffer.Distinct().Count());
        Assert.All(buffer, id => Assert.Contains(id, new[] { new ColliderId(1), new ColliderId(2), new ColliderId(3) }));
    }

    [Fact]
    public void LayerMaskSelectsBalls()
    {
        using var w = new TestWorld(0);
        w.Ball(new(1), 0.5f, new(-1, 0, 0), BodyKind.Static, layer: 0);
        w.Ball(new(2), 0.5f, new(1, 0, 0), BodyKind.Static, layer: 1);
        w.Ball(new(3), 0.5f, new(3, 0, 0), BodyKind.Static, layer: 2);

        var buffer = new ColliderId[8];
        int n = Query(w.Context, new(1, 0, 0), 1.6f, new QueryFilter { Layers = 1u << 1, HitSensors = true }, buffer);
        AssertSameIds(buffer, n, new ColliderId(2));

        n = Query(w.Context, new(1, 0, 0), 1.6f, new QueryFilter { Layers = (1u << 0) | (1u << 2), HitSensors = true }, buffer);
        AssertSameIds(buffer, n, new ColliderId(1), new ColliderId(3));
    }

    [Fact]
    public void SensorsFollowHitSensors()
    {
        using var w = new TestWorld(0);
        w.Ball(new(1), 0.5f, new(0, 0, 0), BodyKind.Static, sensor: true);
        w.Ball(new(2), 0.5f, new(1.5f, 0, 0), BodyKind.Static);

        var buffer = new ColliderId[8];
        int n = Query(w.Context, new(0.75f, 0, 0), 1.2f, new QueryFilter { Layers = 0xFFFFFFFF, HitSensors = false }, buffer);
        AssertSameIds(buffer, n, new ColliderId(2));

        n = Query(w.Context, new(0.75f, 0, 0), 1.2f, new QueryFilter { Layers = 0xFFFFFFFF, HitSensors = true }, buffer);
        AssertSameIds(buffer, n, new ColliderId(1), new ColliderId(2));
    }

    [Fact]
    public void RotatedBoxQueryFindsBall()
    {
        using var w = new TestWorld(0);
        w.Ball(new(5), 0.5f, new(2.5f, 0, 0), BodyKind.Static);
        w.Ball(new(6), 0.5f, new(10, 0, 0), BodyKind.Static);
        w.Ball(new(7), 0.5f, new(10, 0, 10), BodyKind.Static);

        IntPtr box = JoltPhysics.BoxShape_Create(new Vector3(2f, 0.25f, 0.25f).ToVec3(), 0.02f);
        var buffer = new ColliderId[8];

        // Unrotated, the long box points along X and reaches the near ball but not the far one.
        int n = OverlapQueries.Shape(w.Context, box, new Pose(Vector3.Zero, Quaternion.Identity), QueryFilter.Everything, buffer);
        AssertSameIds(buffer, n, new ColliderId(5));

        // Rotation about Y by -45 degrees takes +X to (cos 45, 0, sin 45), so the box points along (8,0,8).
        float s = (float)Math.Sqrt(2.0);
        var pose = new Pose(new Vector3(10f - s, 0, 10f - s), Quaternion.CreateFromAxisAngle(Vector3.UnitY, -MathF.PI * 0.25f));
        n = OverlapQueries.Shape(w.Context, box, pose, QueryFilter.Everything, buffer);
        AssertSameIds(buffer, n, new ColliderId(7));
        JoltPhysics.Shape_Release(box);
    }

    [Fact]
    public void AnyReportsHitAndMiss()
    {
        using var w = new TestWorld(0);
        w.Ball(new(1), 0.5f, new(0, 0, 0), BodyKind.Static);

        IntPtr box = JoltPhysics.BoxShape_Create(new Vector3(0.5f, 0.5f, 0.5f).ToVec3(), 0.02f);
        Assert.True(OverlapQueries.Any(w.Context, box, new Pose(new(0.75f, 0, 0), Quaternion.Identity), QueryFilter.Everything));
        Assert.False(OverlapQueries.Any(w.Context, box, new Pose(new(3, 0, 0), Quaternion.Identity), QueryFilter.Everything));
        JoltPhysics.Shape_Release(box);
    }

    [Fact]
    public void ParallelQueriesMatchSingleThreaded()
    {
        using var w = new TestWorld();
        w.Box(new(100), new(10, 0.5f, 10), new(0, -1, 0), BodyKind.Static);
        for (int i = 0; i < 5; i++)
            w.Ball(new((uint)(10 + i)), 0.5f, new(-4 + 2 * i, 0, 0), BodyKind.Static);

        var buffer = new ColliderId[16];
        int expected = Query(w.Context, Vector3.Zero, 3f, QueryFilter.Everything, buffer);
        var expectedIds = buffer.Take(expected).OrderBy(id => id.Value).ToArray();
        Assert.True(expectedIds.Length > 0);

        const int count = 5000;
        var results = new ColliderId[count][];
        var counts = new int[count];
        Parallel.For(0, count, i =>
        {
            var mine = new ColliderId[16];
            int n = Query(w.Context, Vector3.Zero, 3f, QueryFilter.Everything, mine);
            counts[i] = n;
            results[i] = mine.Take(n).OrderBy(id => id.Value).ToArray();
        });

        for (int i = 0; i < count; i++)
        {
            Assert.Equal(expected, counts[i]);
            Assert.Equal(expectedIds, results[i]);
        }
    }
}
