using System; using System.Numerics; using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>SweepQueries: sphere/box/capsule sweeps with Unity rules, filters, and thread-parallel equality.</summary>
public sealed unsafe class SweepQueriesTests : IDisposable
{
    readonly TestWorld _world = new();
    public void Dispose() => _world.Dispose();

    static QueryFilter Filter(uint layers = 0xFFFFFFFF, bool sensors = true) =>
        new() { Layers = layers, HitSensors = sensors, HitBackFaces = false };

    static void AssertNear(Vector3 expected, Vector3 actual, float tol)
    {
        Assert.True(MathF.Abs(expected.X - actual.X) <= tol && MathF.Abs(expected.Y - actual.Y) <= tol && MathF.Abs(expected.Z - actual.Z) <= tol,
            $"expected {expected}, got {actual}");
    }

    [Fact]
    public void SphereStopsAtFloorWithUpNormal()
    {
        _world.Box(new ColliderId(1), new Vector3(5, 1, 5), Vector3.Zero);
        bool hit = SweepQueries.SphereCast(_world.Context, new Vector3(0, 5, 0), 0.5f, -Vector3.UnitY, 10f, Filter(), out RayHit h);
        Assert.True(hit);
        Assert.Equal(1u, h.Collider.Value);
        Assert.InRange(h.Distance, 3.45f, 3.55f);
        AssertNear(Vector3.UnitY, Vector3.Normalize(h.Normal), 0.01f);
        Assert.InRange(h.Point.Y, 0.95f, 1.05f);
    }

    [Fact]
    public void OverlapAtStartSkippedBySingleReportedByAll()
    {
        _world.Box(new ColliderId(1), new Vector3(1f), new Vector3(0, 0, 3));
        // Sphere starts overlapped with box 1 and pointing away from it; the single cast must not report it.
        Assert.False(SweepQueries.SphereCast(_world.Context, new Vector3(0, 0, 2.8f), 0.5f, -Vector3.UnitZ, 10f, Filter(), out _));

        IntPtr sphere = JoltPhysics.SphereShape_Create(0.5f);
        try
        {
            Span<RayHit> buf = new RayHit[4];
            int n = SweepQueries.ShapeCastAll(_world.Context, sphere, new Pose(new Vector3(0, 0, 2.8f), Quaternion.Identity), -Vector3.UnitZ, 10f, Filter(), buf);
            Assert.True(n >= 1);
            Assert.Equal(1u, buf[0].Collider.Value);
            Assert.Equal(0f, buf[0].Distance);
            Assert.Equal(Vector3.Zero, buf[0].Point);
            Assert.Equal(Vector3.UnitZ, Vector3.Normalize(buf[0].Normal));
        }
        finally { JoltPhysics.Shape_Release(sphere); }
    }

    [Fact]
    public void OverlapAtStartDoesNotMaskLaterHitSingleAndAll()
    {
        _world.Box(new ColliderId(1), new Vector3(1f), new Vector3(0, 0, 0));
        _world.Box(new ColliderId(2), new Vector3(1f), new Vector3(0, 0, 5));
        // Sphere radius 0.5 starts at z=0 overlapped with box 1 (half extent 1), moving +Z toward box 2.
        bool hit = SweepQueries.SphereCast(_world.Context, Vector3.Zero, 0.5f, Vector3.UnitZ, 10f, Filter(), out RayHit h);
        Assert.True(hit);
        Assert.Equal(2u, h.Collider.Value);
        Assert.InRange(h.Distance, 3.45f, 3.55f);
        AssertNear(new Vector3(0, 0, -1), Vector3.Normalize(h.Normal), 0.01f);

        IntPtr sphere = JoltPhysics.SphereShape_Create(0.5f);
        try
        {
            Span<RayHit> buf = new RayHit[4];
            int n = SweepQueries.ShapeCastAll(_world.Context, sphere, new Pose(Vector3.Zero, Quaternion.Identity), Vector3.UnitZ, 10f, Filter(), buf);
            Assert.Equal(2, n);
            RayHit a = default, b = default;
            foreach (var r in buf[..n]) { if (r.Collider.Value == 1u) a = r; else if (r.Collider.Value == 2u) b = r; }
            Assert.Equal(1u, a.Collider.Value);
            Assert.Equal(0f, a.Distance);
            Assert.Equal(Vector3.Zero, a.Point);
            Assert.Equal(new Vector3(0, 0, -1), Vector3.Normalize(a.Normal));
            Assert.Equal(2u, b.Collider.Value);
            Assert.InRange(b.Distance, 3.45f, 3.55f);
            AssertNear(new Vector3(0, 0, -1), Vector3.Normalize(b.Normal), 0.01f);
        }
        finally { JoltPhysics.Shape_Release(sphere); }
    }

    [Fact]
    public void MeshSeveralTrianglesOneClosestHit()
    {
        // Two overlapping quad layers (4 triangles total) at z=5 and z=5.6, both crossed by the +Z sphere sweep.
        // Winding is CCW seen from -Z (the approaching side): (0,2,1)-style so the front faces the sweep.
        var verts = new[]
        {
            new Vec3 { X = -2f, Y = -2f, Z = 5f },    // 0
            new Vec3 { X = 2f, Y = -2f, Z = 5f },     // 1
            new Vec3 { X = 2f, Y = 2f, Z = 5f },      // 2
            new Vec3 { X = -2f, Y = 2f, Z = 5f },     // 3
            new Vec3 { X = -2f, Y = -2f, Z = 5.6f },  // 4
            new Vec3 { X = 2f, Y = -2f, Z = 5.6f },   // 5
            new Vec3 { X = 2f, Y = 2f, Z = 5.6f },    // 6
            new Vec3 { X = -2f, Y = 2f, Z = 5.6f },   // 7
        };
        var tris = new[]
        {
            new IndexedTriangle { I1 = 0, I2 = 2, I3 = 1 },
            new IndexedTriangle { I1 = 0, I2 = 3, I3 = 2 },
            new IndexedTriangle { I1 = 4, I2 = 6, I3 = 5 },
            new IndexedTriangle { I1 = 4, I2 = 7, I3 = 6 },
        };
        IntPtr mesh = default;
        fixed (Vec3* vp = verts)
        fixed (IndexedTriangle* tp = tris)
            mesh = JoltPhysics.MeshShape_Create(vp, verts.Length, tp, tris.Length);
        Assert.NotEqual(IntPtr.Zero, mesh);
        try
        {
            _world.Add(new ColliderId(7), mesh, Vector3.Zero, BodyKind.Static);
            // mesh now owned by world body? TestWorld.Add does not release; avoid double-free: mesh ownership transferred to body, do not release here.
            mesh = IntPtr.Zero;
            bool hit = SweepQueries.SphereCast(_world.Context, Vector3.Zero, 0.5f, Vector3.UnitZ, 10f, Filter(), out RayHit h);
            Assert.True(hit);
            Assert.Equal(7u, h.Collider.Value);
            Assert.InRange(h.Distance, 4.45f, 4.55f);

            Span<RayHit> buf = new RayHit[8];
            IntPtr sphere = JoltPhysics.SphereShape_Create(0.5f);
            try
            {
                int n = SweepQueries.ShapeCastAll(_world.Context, sphere, new Pose(Vector3.Zero, Quaternion.Identity), Vector3.UnitZ, 10f, Filter(), buf);
                Assert.Equal(1, n);
                Assert.Equal(7u, buf[0].Collider.Value);
                Assert.InRange(buf[0].Distance, 4.45f, 4.55f);
            }
            finally { JoltPhysics.Shape_Release(sphere); }
        }
        finally { if (mesh != IntPtr.Zero) JoltPhysics.Shape_Release(mesh); }
    }

    [Fact]
    public void SpherePassesWideGapNotNarrow()
    {
        _world.Box(new ColliderId(1), new Vector3(1, 5, 0.1f), new Vector3(-1.5f, 0, 3));
        _world.Box(new ColliderId(2), new Vector3(1, 5, 0.1f), new Vector3(1.5f, 0, 3));
        _world.Box(new ColliderId(3), new Vector3(0.5f), new Vector3(0, 0, 6));
        // Gap between the walls is 1.0 wide; a 0.4-diameter sphere passes, a 1.2-diameter sphere does not.
        Assert.True(SweepQueries.SphereCast(_world.Context, new Vector3(0, 0, 0), 0.2f, Vector3.UnitZ, 10f, Filter(), out RayHit through));
        Assert.Equal(3u, through.Collider.Value);
        Assert.True(SweepQueries.SphereCast(_world.Context, new Vector3(0, 0, 0), 0.6f, Vector3.UnitZ, 10f, Filter(), out RayHit blocked));
        Assert.True(blocked.Collider.Value == 1u || blocked.Collider.Value == 2u);
    }

    [Fact]
    public void RotatedBoxCast()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 5));
        IntPtr box = JoltPhysics.BoxShape_Create(new Vec3 { X = 0.5f, Y = 0.5f, Z = 0.5f }, 0.02f);
        try
        {
            var rot = Quaternion.CreateFromAxisAngle(Vector3.UnitY, MathF.PI / 4f);
            bool hit = SweepQueries.ShapeCast(_world.Context, box, new Pose(new Vector3(0, 0, 0), rot), Vector3.UnitZ, 10f, Filter(), out RayHit h);
            Assert.True(hit);
            Assert.Equal(1u, h.Collider.Value);
            // Corner of the rotated box reaches to z = sqrt(2)*0.5, so contact is nearer than the unrotated 4.5.
            Assert.InRange(h.Distance, 3.7f, 4.1f);
            AssertNear(new Vector3(0, 0, -1), Vector3.Normalize(h.Normal), 0.01f);
        }
        finally { JoltPhysics.Shape_Release(box); }
    }

    [Fact]
    public void CapsuleCastHitsFloor()
    {
        _world.Box(new ColliderId(1), new Vector3(5, 1, 5), Vector3.Zero);
        IntPtr capsule = JoltPhysics.CapsuleShape_Create(0.5f, 0.5f);
        try
        {
            bool hit = SweepQueries.ShapeCast(_world.Context, capsule, new Pose(new Vector3(0, 4, 0), Quaternion.Identity), -Vector3.UnitY, 10f, Filter(), out RayHit h);
            Assert.True(hit);
            Assert.Equal(1u, h.Collider.Value);
            Assert.InRange(h.Distance, 1.9f, 2.1f);
            AssertNear(Vector3.UnitY, Vector3.Normalize(h.Normal), 0.01f);
        }
        finally { JoltPhysics.Shape_Release(capsule); }
    }

    [Fact]
    public void LayerMask()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 3), layer: 1);
        _world.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(0, 0, 6));
        Assert.True(SweepQueries.SphereCast(_world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(layers: 1u << 1), out RayHit onLayer));
        Assert.Equal(1u, onLayer.Collider.Value);
        Assert.True(SweepQueries.SphereCast(_world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(layers: 1u << 0), out RayHit offLayer));
        Assert.Equal(2u, offLayer.Collider.Value);
    }

    [Fact]
    public void SensorsOnAndOff()
    {
        _world.Box(new ColliderId(1), new Vector3(0.5f), new Vector3(0, 0, 3), sensor: true);
        _world.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(0, 0, 6));
        Assert.True(SweepQueries.SphereCast(_world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(sensors: true), out RayHit sensorHit));
        Assert.Equal(1u, sensorHit.Collider.Value);
        Assert.True(SweepQueries.SphereCast(_world.Context, Vector3.Zero, 0.3f, Vector3.UnitZ, 10f, Filter(sensors: false), out RayHit solidHit));
        Assert.Equal(2u, solidHit.Collider.Value);
    }

    [Fact]
    public void ParallelMatchesSingleThreaded()
    {
        _world.Box(new ColliderId(1), new Vector3(1f), new Vector3(-3, 0, 5));
        _world.Box(new ColliderId(2), new Vector3(1f), new Vector3(0, 0, 6));
        _world.Box(new ColliderId(3), new Vector3(1f), new Vector3(3, 0, 7));
        _world.Box(new ColliderId(4), new Vector3(5, 1, 5), new Vector3(0, -2, 6));
        const int casts = 5000;
        var origins = new Vector3[casts]; var dirs = new Vector3[casts]; var radii = new float[casts];
        var rng = new Random(99);
        for (int i = 0; i < casts; i++)
        {
            origins[i] = new Vector3((float)(rng.NextDouble() * 8 - 4), (float)(rng.NextDouble() * 4 - 1), 0f);
            dirs[i] = Vector3.Normalize(new Vector3((float)(rng.NextDouble() - 0.5), (float)(rng.NextDouble() - 0.5) * 0.3f, 1f));
            radii[i] = 0.2f + (float)rng.NextDouble() * 0.5f;
        }
        var expectedCollider = new uint[casts]; var expectedDist = new float[casts];
        for (int i = 0; i < casts; i++)
        {
            bool hit = SweepQueries.SphereCast(_world.Context, origins[i], radii[i], dirs[i], 20f, Filter(), out RayHit h);
            expectedCollider[i] = hit ? h.Collider.Value : 0u;
            expectedDist[i] = hit ? h.Distance : 0f;
        }
        var actualCollider = new uint[casts]; var actualDist = new float[casts];
        Parallel.For(0, casts, i =>
        {
            bool hit = SweepQueries.SphereCast(_world.Context, origins[i], radii[i], dirs[i], 20f, Filter(), out RayHit h);
            actualCollider[i] = hit ? h.Collider.Value : 0u;
            actualDist[i] = hit ? h.Distance : 0f;
        });
        for (int i = 0; i < casts; i++)
        {
            Assert.Equal(expectedCollider[i], actualCollider[i]);
            Assert.Equal(expectedDist[i], actualDist[i], 4);
        }
    }
}
