using System; using System.Numerics; using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>RayQueries: Unity distance/front-face rules, closest hit, filters, and thread-parallel equality.</summary>
public sealed unsafe class RayQueriesTests : IDisposable
{
    readonly TestWorld _world = new();

    public void Dispose() => _world.Dispose();

    static QueryFilter Filter(uint layers = 0xFFFFFFFF, bool sensors = true, bool backFaces = false) =>
        new() { Layers = layers, HitSensors = sensors, HitBackFaces = backFaces };

    BodyId Quad(ColliderId id, Vector3 at)
    {
        Span<Vec3> verts = stackalloc Vec3[4];
        verts[0] = new Vector3(-1, -1, 0).ToVec3();
        verts[1] = new Vector3(1, -1, 0).ToVec3();
        verts[2] = new Vector3(1, 1, 0).ToVec3();
        verts[3] = new Vector3(-1, 1, 0).ToVec3();
        Span<IndexedTriangle> tris = stackalloc IndexedTriangle[]
        {
            new() { I1 = 0, I2 = 2, I3 = 1 },
            new() { I1 = 0, I2 = 3, I3 = 2 },
        };
        fixed (Vec3* v = verts)
        fixed (IndexedTriangle* t = tris)
        {
            IntPtr shape = JoltPhysics.MeshShape_Create(v, 4, t, 2);
            return _world.Add(id, shape, at, BodyKind.Static);
        }
    }

    [Fact]
    public void ClosestOfThreeBoxes()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 2));
        _world.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(0, 0, 5));
        _world.Box(new ColliderId(3), new Vector3(0.5f), new Vector3(0, 0, 9));
        bool hit = RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), out RayHit h);
        Assert.True(hit);
        Assert.Equal(1u, h.Collider.Value);
        Assert.Equal(1.5f, h.Distance, 3);
    }

    [Fact]
    public void MaxDistanceRespected()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 5));
        Assert.False(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 4f, Filter(), out _));
        Assert.True(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 6f, Filter(), out _));
        Assert.False(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.Zero, 10f, Filter(), out _));
        Assert.False(RayQueries.Raycast(_world.Context, Vector3.Zero, new Vector3(float.NaN, 0, 0), 10f, Filter(), out _));
    }

    [Fact]
    public void LayerMask()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 3), layer: 1);
        Assert.False(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(layers: 1u << 0), out _));
        Assert.True(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(layers: 1u << 1), out RayHit h));
        Assert.Equal(1u, h.Collider.Value);
    }

    [Fact]
    public void SensorsOnAndOff()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 3), sensor: true);
        _world.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(0, 0, 6));
        Assert.True(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(sensors: true), out RayHit on));
        Assert.Equal(1u, on.Collider.Value);
        Assert.True(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(sensors: false), out RayHit off));
        Assert.Equal(2u, off.Collider.Value);
    }

    [Fact]
    public void OriginInsideNotHit()
    {
        _world.Box(new ColliderId(1), new Vector3(1f), Vector3.Zero);
        _world.Ball(new ColliderId(2), 1f, new Vector3(10, 0, 0));
        Assert.False(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(), out _));
        Assert.False(RayQueries.Raycast(_world.Context, new Vector3(10, 0, 0), Vector3.UnitZ, 10f, Filter(), out _));
    }

    [Fact]
    public void MeshQuadFrontOnlyAndBackWithSetting()
    {
        Quad(new ColliderId(1), new Vector3(0, 0, 3));
        Assert.True(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(), out RayHit front));
        Assert.Equal(1u, front.Collider.Value);
        Assert.Equal(3f, front.Distance, 3);
        Assert.Equal(new Vector3(0, 0, -1), Vector3.Normalize(front.Normal));
        Assert.False(RayQueries.Raycast(_world.Context, new Vector3(0, 0, 6), -Vector3.UnitZ, 10f, Filter(), out _));
        Assert.True(RayQueries.Raycast(_world.Context, new Vector3(0, 0, 6), -Vector3.UnitZ, 10f, Filter(backFaces: true), out RayHit back));
        Assert.Equal(1u, back.Collider.Value);
        Assert.Equal(3f, back.Distance, 3);
    }

    [Fact]
    public void RaycastAllOneHitPerColliderAndFullBuffer()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 2));
        _world.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(0, 0, 5));
        _world.Box(new ColliderId(3), new Vector3(0.5f), new Vector3(0, 0, 8));
        Span<RayHit> buf = new RayHit[8];
        int n = RayQueries.RaycastAll(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), buf);
        Assert.Equal(3, n);
        var seen = new System.Collections.Generic.HashSet<uint>();
        for (int i = 0; i < n; i++) Assert.True(seen.Add(buf[i].Collider.Value));
        Assert.Contains(1u, seen); Assert.Contains(2u, seen); Assert.Contains(3u, seen);
        Span<RayHit> small = new RayHit[2];
        int m = RayQueries.RaycastAll(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), small);
        Assert.Equal(2, m);
    }

    [Fact]
    public void NormalAndPoint()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 3));
        Assert.True(RayQueries.Raycast(_world.Context, new Vector3(0, 0, 0), Vector3.UnitZ, 10f, Filter(), out RayHit h));
        Assert.Equal(new Vector3(0, 0, -1), Vector3.Normalize(h.Normal));
        Assert.Equal(new Vector3(0, 0, 2.5f), h.Point);
        Assert.Equal(2.5f, h.Distance, 3);
    }

    [Fact]
    public void ParallelMatchesSingleThreaded()
    {
        _world.Box(new ColliderId(1), new Vector3(1f), new Vector3(-3, 0, 5));
        _world.Box(new ColliderId(2), new Vector3(1f), new Vector3(0, 0, 6));
        _world.Box(new ColliderId(3), new Vector3(1f), new Vector3(3, 0, 7));
        const int rays = 20000;
        var origins = new Vector3[rays]; var dirs = new Vector3[rays];
        var rng = new Random(1234);
        for (int i = 0; i < rays; i++)
        {
            origins[i] = new Vector3((float)(rng.NextDouble() * 8 - 4), (float)(rng.NextDouble() * 2 - 1), 0f);
            dirs[i] = Vector3.Normalize(new Vector3((float)(rng.NextDouble() - 0.5), (float)(rng.NextDouble() - 0.5) * 0.2f, 1f));
        }
        var expectedCollider = new uint[rays]; var expectedDist = new float[rays];
        for (int i = 0; i < rays; i++)
        {
            bool hit = RayQueries.Raycast(_world.Context, origins[i], dirs[i], 30f, Filter(), out RayHit h);
            expectedCollider[i] = hit ? h.Collider.Value : 0u;
            expectedDist[i] = hit ? h.Distance : 0f;
        }
        var actualCollider = new uint[rays]; var actualDist = new float[rays];
        Parallel.For(0, rays, i =>
        {
            bool hit = RayQueries.Raycast(_world.Context, origins[i], dirs[i], 30f, Filter(), out RayHit h);
            actualCollider[i] = hit ? h.Collider.Value : 0u;
            actualDist[i] = hit ? h.Distance : 0f;
        });
        for (int i = 0; i < rays; i++)
        {
            Assert.Equal(expectedCollider[i], actualCollider[i]);
            Assert.Equal(expectedDist[i], actualDist[i], 4);
        }
    }

    [Fact]
    public void RaycastAllClosestHitPerColliderOnMesh()
    {
        // Two parallel quads in one mesh (one collider): the nearer quad must win, in either arrival order.
        Span<Vec3> verts = stackalloc Vec3[8];
        verts[0] = new Vector3(-1, -1, 0).ToVec3();
        verts[1] = new Vector3(1, -1, 0).ToVec3();
        verts[2] = new Vector3(1, 1, 0).ToVec3();
        verts[3] = new Vector3(-1, 1, 0).ToVec3();
        verts[4] = new Vector3(-1, -1, 3).ToVec3();
        verts[5] = new Vector3(1, -1, 3).ToVec3();
        verts[6] = new Vector3(1, 1, 3).ToVec3();
        verts[7] = new Vector3(-1, 1, 3).ToVec3();
        Span<IndexedTriangle> tris = stackalloc IndexedTriangle[]
        {
            new() { I1 = 0, I2 = 2, I3 = 1 },
            new() { I1 = 0, I2 = 3, I3 = 2 },
            new() { I1 = 4, I2 = 6, I3 = 5 },
            new() { I1 = 4, I2 = 7, I3 = 6 },
        };
        IntPtr shape;
        fixed (Vec3* v = verts)
        fixed (IndexedTriangle* t = tris)
            shape = JoltPhysics.MeshShape_Create(v, 8, t, 4);
        _world.Add(new ColliderId(1), shape, new Vector3(0, 0, 3), BodyKind.Static);
        Span<RayHit> buf = new RayHit[4];
        int n = RayQueries.RaycastAll(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(backFaces: true), buf);
        Assert.Equal(1, n);
        Assert.Equal(1u, buf[0].Collider.Value);
        Assert.Equal(3f, buf[0].Distance, 3);
    }

    [Fact]
    public void RaycastAllBackFaceNormalAgainstRay()
    {
        Quad(new ColliderId(1), new Vector3(0, 0, 3));
        Span<RayHit> buf = new RayHit[4];
        int n = RayQueries.RaycastAll(_world.Context, new Vector3(0, 0, 6), -Vector3.UnitZ, 10f, Filter(backFaces: true), buf);
        Assert.Equal(1, n);
        Assert.Equal(1u, buf[0].Collider.Value);
        Assert.Equal(3f, buf[0].Distance, 3);
        Assert.True(Vector3.Dot(buf[0].Normal, -Vector3.UnitZ) < 0f,
            $"back-face normal must point against the ray, got {buf[0].Normal}");
    }

    BodyId Triangle(ColliderId id, Vector3 a, Vector3 b, Vector3 c, Vector3 at) =>
        _world.Add(id, MeshShapes.Mesh([a, b, c], [0, 1, 2], Vector3.One), at, BodyKind.Static);

    [Fact]
    public void MeshTriangleFrontIsCrossProductSide()
    {
        // cross(b-a, c-a) = +Z
        Triangle(new(1), new(-1, -1, 0), new(1, -1, 0), new(0, 1, 0), new(0, 0, 3));
        Assert.True(RayQueries.Raycast(_world.Context, new(0, 0, 6), -Vector3.UnitZ, 10f, Filter(), out RayHit front));
        Assert.Equal(Vector3.UnitZ, front.Normal);
        Assert.False(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(), out _));
        Assert.True(RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 10f, Filter(backFaces: true), out RayHit back));
        Assert.Equal(-Vector3.UnitZ, back.Normal);
    }

    [Fact]
    public void SlopeGivesTheSlopeNormal()
    {
        float rise = 5f * MathF.Tan(MathF.PI / 6f);
        Triangle(new(1), new(-5, -rise, -5), new(0, rise, 5), new(5, -rise, -5), Vector3.Zero);
        var expected = new Vector3(0, MathF.Cos(MathF.PI / 6f), -MathF.Sin(MathF.PI / 6f));
        Span<RayHit> all = new RayHit[4];
        Assert.True(RayQueries.Raycast(_world.Context, new(0, 5, 0), -Vector3.UnitY, 10f, Filter(), out RayHit one));
        Assert.Equal(1, RayQueries.RaycastAll(_world.Context, new(0, 5, 0), -Vector3.UnitY, 10f, Filter(), all));
        Assert.True(Vector3.Distance(expected, one.Normal) < 1e-4f, $"{one.Normal}");
        Assert.True(Vector3.Distance(expected, all[0].Normal) < 1e-4f, $"{all[0].Normal}");
    }

    [Fact]
    public void RaycastAllCompoundSecondPartNormal()
    {
        IntPtr box = PrimitiveShapes.Box(Vector3.One);
        Quaternion turn = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 6f);
        BodyShape shape = CompoundBuilder.Build([new() { Shape = box, Rotation = Quaternion.Identity }, new() { Shape = box, Position = new(5, 0, 0), Rotation = turn }]);
        BodyId body = _world.Add(new(1), shape.Root, Vector3.Zero, BodyKind.Static);
        _world.Context.Colliders.Set(body, shape.Compound, [new(1), new(2)]);
        Span<RayHit> all = new RayHit[4];
        Assert.Equal(1, RayQueries.RaycastAll(_world.Context, new(5, 0, -5), Vector3.UnitZ, 20f, Filter(), all));
        Assert.Equal(new ColliderId(2), all[0].Collider);
        Vector3 expected = Vector3.Transform(-Vector3.UnitZ, turn);
        Assert.True(Vector3.Distance(expected, all[0].Normal) < 1e-4f, $"{all[0].Normal}");
    }

    [Fact]
    public void NoAllocationAfterWarmUp()
    {
        _world.Box(new ColliderId(1), new Vector3(1f), new Vector3(0, 0, 5));
        RayHit[] buf = new RayHit[4];
        for (int i = 0; i < 100; i++)
        {
            RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), out _);
            RayQueries.RaycastAll(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), buf);
        }
        GC.Collect(); GC.WaitForPendingFinalizers(); GC.Collect();
        long delta = Allocations.Steady(() =>
        {
            for (int i = 0; i < 1000; i++)
            {
                RayQueries.Raycast(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), out _);
                RayQueries.RaycastAll(_world.Context, Vector3.Zero, Vector3.UnitZ, 20f, Filter(), buf);
            }
        });
        Assert.Equal(0, delta);
    }
}
