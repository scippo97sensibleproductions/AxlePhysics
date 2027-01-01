using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;

namespace AxlePhysics.Tests;

/// <summary>Exact geometry between two shapes outside any simulated world, against known analytic answers.</summary>
public sealed unsafe class ShapePairsTests : IDisposable
{
    // Jolt's process-wide state must be initialised before any shape is created.
    readonly TestWorld world = new(0);
    readonly List<IntPtr> owned = new();

    static IntPtr Box(float size) => PrimitiveShapes.Box(new Vector3(size));
    static Pose At(Vector3 p) => new(p, Quaternion.Identity);

    IntPtr Own(IntPtr shape) { owned.Add(shape); return shape; }
    static void Release(IntPtr shape) => JoltPhysics.Shape_Release(shape);

    IntPtr SlopeMesh()
    {
        // 30-degree ramp rising towards +X, width 10 in Z, from y=0 to y=tan(30)*10. Front face up.
        float top = 10f * MathF.Tan(MathF.PI / 6f);
        Vector3[] v = [new(-5f, 0f, -5f), new(-5f, 0f, 5f), new(5f, top, -5f), new(5f, top, 5f)];
        return Own(MeshShapes.Mesh(v, [0, 1, 2, 1, 3, 2], Vector3.One));
    }

    IntPtr CornerMesh()
    {
        // Floor y=0 (front +Y) and wall x=0 (front +X) meeting along the Z axis; free space is x>0, y>0.
        Vector3[] v = [new(0f, 0f, -5f), new(0f, 0f, 5f), new(5f, 0f, -5f), new(5f, 0f, 5f), new(0f, 5f, -5f), new(0f, 5f, 5f)];
        return Own(MeshShapes.Mesh(v, [0, 1, 2, 1, 3, 2, 0, 4, 1, 1, 4, 5], Vector3.One));
    }

    void ReleaseAllShapes()
    {
        foreach (IntPtr s in owned) if (s != IntPtr.Zero) Release(s);
        owned.Clear();
    }

    public void Dispose()
    {
        ReleaseAllShapes();
        world.Dispose();
    }

    [Fact]
    public void BoxAgainstBox_OverlappingByPointOneOnX()
    {
        IntPtr a = Own(Box(2f)); // [-1,1]^3 centred at origin
        IntPtr b = Own(Box(2f));
        var pa = At(Vector3.Zero);
        var pb = At(new Vector3(1.9f, 0f, 0f)); // shifted +X by 1.9: overlap 1 - 0.9 = 0.1 on X

        // Boxes carry a 0.02 convex radius from PrimitiveShapes, measured inside the half
        // extent (faces at 1.0), so the overlap is 1 - 0.9 = 0.1.
        Assert.True(ShapePairs.ComputePenetration(a, pa, b, pb, out Vector3 dir, out float dist));
        Assert.True(dist > 0.099f && dist < 0.101f, $"depth {dist}");
        Assert.True(dir.X < -0.999f, $"direction {dir}"); // A moves away from B, along -X
        Assert.Equal(0f, dir.Y, 3);
        Assert.Equal(0f, dir.Z, 3);
        Assert.Equal(1f, dir.Length(), 4);

        var moved = new Pose(pa.Position + dir * dist, pa.Rotation);
        Assert.False(ShapePairs.ComputePenetration(a, moved, b, pb, out _, out _), "moving A by the result must separate them");
    }

    [Fact]
    public void SphereAgainstSlope_MovesAlongSurfaceNormal()
    {
        IntPtr ramp = SlopeMesh();
        IntPtr ball = Own(PrimitiveShapes.Sphere(1f));
        float tan30 = MathF.Tan(MathF.PI / 6f);

        // The ramp is lowered so its surface passes through the origin; sphere centre 0.5 along the normal:
        // depth = 1 - 0.5 = 0.5, direction = surface normal.
        Vector3 n = new(-0.5f, MathF.Cos(MathF.PI / 6f), 0f);
        var ps = new Pose(n * 0.5f, Quaternion.Identity);
        var pm = At(new Vector3(0f, -5f * tan30, 0f));

        Assert.True(ShapePairs.ComputePenetration(ball, ps, ramp, pm, out Vector3 dir, out float dist));
        Assert.InRange(dist, 0.49f, 0.51f);
        Assert.Equal(n.X, dir.X, 2);
        Assert.Equal(n.Y, dir.Y, 2);
        Assert.Equal(0f, dir.Z, 3);

        var moved = new Pose(ps.Position + dir * dist, ps.Rotation);
        Assert.False(ShapePairs.ComputePenetration(ball, moved, ramp, pm, out _, out _));
    }

    [Fact]
    public void HullInCorner_SeparatesAfterRepeatedPushes()
    {
        IntPtr corner = CornerMesh();
        // 2x2x2 box pushed into the corner: penetrates the floor (y=0) by 0.3 and the wall (x=0) by 0.4.
        IntPtr hull = Own(Box(2f));
        var ph = At(new Vector3(0.6f, 0.7f, 0f));
        var pc = At(Vector3.Zero);

        // After separating, the box centre sits one half extent (1.0) from each wall.
        Assert.True(ShapePairs.ComputePenetration(hull, ph, corner, pc, out Vector3 dir, out float dist));
        var moved = new Pose(ph.Position + dir * dist, ph.Rotation);
        Assert.False(ShapePairs.ComputePenetration(hull, moved, corner, pc, out _, out _),
            "after the push the hull must no longer overlap the corner");
        Assert.InRange(moved.Position.X, 0.9f, 1.05f);
        Assert.InRange(moved.Position.Y, 0.9f, 1.05f);
        Assert.InRange(dir.Z, -0.01f, 0.01f); // Jolt's solver tolerance
    }

    [Fact]
    public void NotTouching_ReturnsFalse()
    {
        IntPtr a = Own(Box(2f));
        IntPtr b = Own(Box(2f));
        Assert.False(ShapePairs.ComputePenetration(a, At(Vector3.Zero), b, At(new Vector3(4f, 0f, 0f)), out Vector3 dir, out float dist));
        Assert.Equal(Vector3.Zero, dir);
        Assert.Equal(0f, dist);
    }

    [Fact]
    public void ClosestPoint_BoxFaceEdgeCorner()
    {
        IntPtr box = Own(Box(2f)); // faces at 1.0, convex radius measured inside
        Pose p = At(Vector3.Zero);

        Vector3 face = ShapePairs.ClosestPoint(box, p, new Vector3(3f, 0.2f, -0.1f));
        Assert.Equal(1f, face.X, 3);
        Assert.Equal(0.2f, face.Y, 4);
        Assert.Equal(-0.1f, face.Z, 4);

        // Jolt rounds box edges by the 0.02 convex radius: up to 0.0059 per axis at an edge, 0.0085 at a corner.
        Vector3 edge = ShapePairs.ClosestPoint(box, p, new Vector3(3f, 3f, 0.3f));
        Assert.True(Vector3.Distance(new Vector3(1f, 1f, 0.3f), edge) < 0.009f, $"{edge}");

        Vector3 corner = ShapePairs.ClosestPoint(box, p, new Vector3(3f, 3f, 3f));
        Assert.True(Vector3.Distance(Vector3.One, corner) < 0.015f, $"{corner}");
    }

    [Fact]
    public void ClosestPoint_Capsule()
    {
        IntPtr capsule = Own(PrimitiveShapes.Capsule(3f, 0.5f, 1)); // axis Y, half cylinder 1.0
        Pose p = At(Vector3.Zero);

        Vector3 side = ShapePairs.ClosestPoint(capsule, p, new Vector3(2f, 0.3f, 0f));
        Assert.Equal(0.5f, side.X, 3);
        Assert.Equal(0.3f, side.Y, 4);

        // Beyond the top cap: cap centre (0,1,0), radius 0.5; point (0,3,0) -> (0,1.5,0).
        Vector3 cap = ShapePairs.ClosestPoint(capsule, p, new Vector3(0f, 3f, 0f));
        Assert.Equal(1.5f, cap.Y, 3);
        Assert.Equal(0f, cap.X, 4);
    }

    [Fact]
    public void ClosestPoint_RotatedHull()
    {
        // Cube of half extent 1 (no convex radius) rotated 45 degrees about Z.
        Vector3[] pts = new Vector3[8];
        int i = 0;
        foreach (float x in new[] { -1f, 1f })
            foreach (float y in new[] { -1f, 1f })
                foreach (float z in new[] { -1f, 1f })
                    pts[i++] = new Vector3(x, y, z);
        IntPtr hull = Own(MeshShapes.ConvexHull(pts, Vector3.One));
        var rot = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI / 4f);
        var pose = new Pose(Vector3.Zero, rot);

        // The cube stands on its edge, so the edge at x = sqrt(2) is nearest.
        Vector3 got = ShapePairs.ClosestPoint(hull, pose, new Vector3(2f, 0f, 0f));
        Assert.Equal(MathF.Sqrt(2f), got.X, 2);
        Assert.Equal(0f, got.Y, 2);
        Assert.Equal(0f, got.Z, 3);
    }

    [Fact]
    public void ClosestPoint_HullWithOffsetCentreOfMass()
    {
        var pts = new Vector3[8];
        for (int i = 0; i < 8; i++) pts[i] = new Vector3(5 + (i & 1), i >> 1 & 1, i >> 2);
        IntPtr hull = Own(MeshShapes.ConvexHull(pts, Vector3.One));
        Pose p = At(new Vector3(0f, 10f, 0f));
        var inside = new Vector3(5.2f, 10.5f, 0.5f);
        Assert.Equal(inside, ShapePairs.ClosestPoint(hull, p, inside));
        Vector3 got = ShapePairs.ClosestPoint(hull, p, new Vector3(0.5f, 10.5f, 0.5f));
        Assert.True(Vector3.Distance(new Vector3(5f, 10.5f, 0.5f), got) < 0.01f, $"{got}");
    }

    [Fact]
    public void ClosestPoint_InsideReturnedUnchanged()
    {
        IntPtr box = Own(Box(2f));
        Vector3 inside = new(0.3f, -0.2f, 0.1f);
        Assert.Equal(inside, ShapePairs.ClosestPoint(box, At(Vector3.Zero), inside));

        IntPtr hull = Own(MeshShapes.ConvexHull(
            new[]
            {
                new Vector3(-1f, -1f, -1f), new Vector3(1f, -1f, -1f), new Vector3(1f, 1f, -1f), new Vector3(-1f, 1f, -1f),
                new Vector3(-1f, -1f, 1f), new Vector3(1f, -1f, 1f), new Vector3(1f, 1f, 1f), new Vector3(-1f, 1f, 1f),
            }, Vector3.One));
        Assert.Equal(inside, ShapePairs.ClosestPoint(hull, At(Vector3.Zero), inside));

        IntPtr ball = Own(PrimitiveShapes.Sphere(1f));
        Assert.Equal(inside, ShapePairs.ClosestPoint(ball, At(Vector3.Zero), inside));
    }

    [Fact]
    public void FiveKmFromOrigin_EverythingStillWorks()
    {
        Vector3 far = new(5000f, -3000f, 4000f);
        IntPtr a = Own(Box(2f));
        IntPtr b = Own(Box(2f));
        var pa = At(far);
        var pb = At(far + new Vector3(1.9f, 0f, 0f));

        Assert.True(ShapePairs.ComputePenetration(a, pa, b, pb, out Vector3 dir, out float dist));
        Assert.True(dist > 0.099f && dist < 0.101f, $"depth {dist}");
        Assert.True(dir.X < -0.999f, $"direction {dir}");
        var moved = new Pose(pa.Position + dir * dist, pa.Rotation);
        Assert.False(ShapePairs.ComputePenetration(a, moved, b, pb, out _, out _));

        Vector3 face = ShapePairs.ClosestPoint(a, pa, far + new Vector3(3f, 0.2f, -0.1f));
        Assert.Equal(far.X + 1f, face.X, 2);
        Assert.Equal(far.Y + 0.2f, face.Y, 2);
        Assert.Equal(far.Z - 0.1f, face.Z, 2);

        IntPtr ball = Own(PrimitiveShapes.Sphere(1f));
        Vector3 onSphere = ShapePairs.ClosestPoint(ball, At(far), far + new Vector3(0f, 3f, 0f));
        Assert.Equal(far.Y + 1f, onSphere.Y, 2);
        Assert.Equal(far.X, onSphere.X, 2);

        // Ray against the box from far away: box face at far.X - 1.
        Assert.True(ShapePairs.Raycast(a, pa, far + new Vector3(-5f, 0f, 0f), Vector3.UnitX, 20f, out RayHit hit));
        Assert.Equal(4f, hit.Distance, 2);
        Assert.Equal(far.X - 1f, hit.Point.X, 2);
        Assert.Equal(far.Y, hit.Point.Y, 2);
        Assert.Equal(-1f, hit.Normal.X, 2);
        Assert.Equal(0u, hit.Collider.Value);
    }

    [Fact]
    public void ParallelCalls_MatchSingleThreaded()
    {
        IntPtr a = Own(Box(2f));
        IntPtr b = Own(Box(2f));
        IntPtr ball = Own(PrimitiveShapes.Sphere(1f));
        IntPtr capsule = Own(PrimitiveShapes.Capsule(3f, 0.5f, 1));
        var poses = new[]
        {
            At(Vector3.Zero), At(new Vector3(1.9f, 0f, 0f)),
            At(new Vector3(0f, 0.5f, 0f)), At(new Vector3(3f, 0f, 0f)),
        };

        const int N = 10000;
        var expectedPen = new (bool ok, Vector3 dir, float dist)[N];
        var expectedClosest = new Vector3[N];
        for (int i = 0; i < N; i++)
        {
            switch (i % 4)
            {
                case 0:
                    expectedPen[i] = RunPen(a, poses[0], b, poses[1]);
                    expectedClosest[i] = ShapePairs.ClosestPoint(a, poses[0], new Vector3(3f, 0.2f, -0.1f));
                    break;
                case 1:
                    expectedPen[i] = RunPen(ball, poses[2], a, poses[0]);
                    expectedClosest[i] = ShapePairs.ClosestPoint(ball, poses[2], new Vector3(3f, 0.5f, 0f));
                    break;
                case 2:
                    expectedPen[i] = RunPen(capsule, poses[3], a, poses[1]);
                    expectedClosest[i] = ShapePairs.ClosestPoint(capsule, poses[3], new Vector3(3f, 3f, 0f));
                    break;
                default:
                    expectedPen[i] = RunPen(a, poses[3], b, poses[0]);
                    expectedClosest[i] = ShapePairs.ClosestPoint(b, poses[1], new Vector3(1.9f + 3f, 0f, 0f));
                    break;
            }
        }

        var gotPen = new (bool ok, Vector3 dir, float dist)[N];
        var gotClosest = new Vector3[N];
        Parallel.For(0, N, i =>
        {
            switch (i % 4)
            {
                case 0:
                    gotPen[i] = RunPen(a, poses[0], b, poses[1]);
                    gotClosest[i] = ShapePairs.ClosestPoint(a, poses[0], new Vector3(3f, 0.2f, -0.1f));
                    break;
                case 1:
                    gotPen[i] = RunPen(ball, poses[2], a, poses[0]);
                    gotClosest[i] = ShapePairs.ClosestPoint(ball, poses[2], new Vector3(3f, 0.5f, 0f));
                    break;
                case 2:
                    gotPen[i] = RunPen(capsule, poses[3], a, poses[1]);
                    gotClosest[i] = ShapePairs.ClosestPoint(capsule, poses[3], new Vector3(3f, 3f, 0f));
                    break;
                default:
                    gotPen[i] = RunPen(a, poses[3], b, poses[0]);
                    gotClosest[i] = ShapePairs.ClosestPoint(b, poses[1], new Vector3(1.9f + 3f, 0f, 0f));
                    break;
            }
        });

        for (int i = 0; i < N; i++)
        {
            Assert.Equal(expectedPen[i].ok, gotPen[i].ok);
            Assert.True(Vector3.Distance(expectedPen[i].dir, gotPen[i].dir) <= 1e-4f,
                $"i={i} dir expected {expectedPen[i].dir} got {gotPen[i].dir}");
            Assert.True(MathF.Abs(expectedPen[i].dist - gotPen[i].dist) <= 1e-4f,
                $"i={i} dist expected {expectedPen[i].dist} got {gotPen[i].dist}");
            Assert.True(Vector3.Distance(expectedClosest[i], gotClosest[i]) <= 1e-4f,
                $"i={i} closest expected {expectedClosest[i]} got {gotClosest[i]}");
        }
    }

    static (bool, Vector3, float) RunPen(IntPtr s1, Pose p1, IntPtr s2, Pose p2)
    {
        bool ok = ShapePairs.ComputePenetration(s1, p1, s2, p2, out Vector3 d, out float dist);
        return (ok, ok ? d : Vector3.Zero, ok ? dist : 0f);
    }

    [Fact]
    public void ReleaseAll_ThenNewCallsWork()
    {
        IntPtr a = Own(Box(2f));
        IntPtr b = Own(Box(2f));
        Assert.True(ShapePairs.ComputePenetration(a, At(Vector3.Zero), b, At(new Vector3(1.9f, 0f, 0f)), out _, out _));

        ShapePairs.ReleaseAll();

        Assert.True(ShapePairs.ComputePenetration(a, At(Vector3.Zero), b, At(new Vector3(1.9f, 0f, 0f)), out Vector3 dir, out float dist));
        Assert.True(dist > 0.099f && dist < 0.101f, $"depth {dist}");
        Assert.True(dir.X < -0.999f, $"direction {dir}");

        Vector3 cp = ShapePairs.ClosestPoint(a, At(Vector3.Zero), new Vector3(3f, 0f, 0f));
        Assert.Equal(1f, cp.X, 3);
    }

    [Fact]
    public void CallerShapeReleasedRightAfterCall_BenchStaysUsable()
    {
        // The bench holds the caller's shape only through Jolt's own reference, so releasing
        // the caller's handle right after the call must leave later calls (which rebuild the
        // bench body on another shape) intact.
        IntPtr temp = PrimitiveShapes.Box(new Vector3(2f));
        IntPtr other = Own(Box(2f));
        Assert.True(ShapePairs.ComputePenetration(temp, At(Vector3.Zero), other, At(new Vector3(1.9f, 0f, 0f)), out _, out _));
        Release(temp); // caller drops its handle immediately

        Assert.True(ShapePairs.ComputePenetration(other, At(Vector3.Zero), other, At(new Vector3(1.9f, 0f, 0f)), out Vector3 dir, out float dist));
        Assert.True(dist > 0.099f && dist < 0.101f, $"depth {dist}");
        Assert.True(dir.X < -0.999f, $"direction {dir}");
    }

    [Fact]
    public void Raycast_SingleShape_FrontHitAndMiss()
    {
        IntPtr box = Own(Box(2f));
        Pose p = At(Vector3.Zero);

        Assert.True(ShapePairs.Raycast(box, p, new Vector3(-5f, 0.3f, 0.2f), Vector3.UnitX, 20f, out RayHit hit));
        Assert.Equal(4f, hit.Distance, 3);
        Assert.Equal(-1f, hit.Point.X, 3);
        Assert.Equal(0.3f, hit.Point.Y, 3);
        Assert.Equal(-1f, hit.Normal.X, 3);
        Assert.Equal(0u, hit.Collider.Value);

        Assert.False(ShapePairs.Raycast(box, p, new Vector3(-5f, 3f, 0f), Vector3.UnitX, 20f, out _));
        Assert.False(ShapePairs.Raycast(box, p, new Vector3(-5f, 0f, 0f), Vector3.UnitY, 20f, out _));
        // Back faces are ignored, so a ray starting inside escapes without a hit.
        Assert.False(ShapePairs.Raycast(box, p, Vector3.Zero, Vector3.UnitX, 20f, out _));
    }

    [Fact]
    public void SweepStopsAtTheSurfaceFarFromTheOrigin()
    {
        IntPtr box = Own(Box(1f)); Vector3 far = new(3000f, 50f, -2000f);
        Assert.True(ShapePairs.Sweep(box, At(far + new Vector3(0f, 3f, 0f)), box, At(far), -Vector3.UnitY, 5f, out float distance, out Vector3 normal));
        Assert.InRange(distance, 1.995f, 2.005f);
        Assert.InRange(normal.Y, 0.999f, 1.001f);
        Assert.False(ShapePairs.Sweep(box, At(far + new Vector3(0f, 3f, 0f)), box, At(far), -Vector3.UnitY, 1.9f, out _, out _));
        Assert.False(ShapePairs.Sweep(box, At(far + new Vector3(0f, 3f, 0f)), box, At(far), Vector3.UnitY, 5f, out _, out _));
    }

    [Fact]
    public void SweepReportsAStartOverlapAtZeroEvenWhenLeaving()
    {
        IntPtr box = Own(Box(1f));
        foreach (Vector3 direction in new[] { Vector3.UnitY, -Vector3.UnitY, Vector3.UnitX })
        {
            Assert.True(ShapePairs.Sweep(box, At(new Vector3(0f, 0.9f, 0f)), box, At(Vector3.Zero), direction, 2f, out float distance, out _));
            Assert.Equal(0f, distance);
        }
    }

    [Fact]
    public void SweepEndsWherePenetrationBegins()
    {
        IntPtr ball = Own(PrimitiveShapes.Sphere(0.3f)), slope = SlopeMesh(); var random = new Random(3); int hits = 0;
        for (int i = 0; i < 200; i++)
        {
            Vector3 start = new((float)random.NextDouble() * 8f - 4f, 8f, (float)random.NextDouble() * 8f - 4f);
            Vector3 direction = Vector3.Normalize(new((float)random.NextDouble() - 0.5f, -1f, (float)random.NextDouble() - 0.5f));
            if (!ShapePairs.Sweep(ball, At(start), slope, At(Vector3.Zero), direction, 12f, out float distance, out Vector3 normal)) continue;
            hits++;
            Assert.False(ShapePairs.ComputePenetration(ball, At(start + direction * (distance - 0.003f)), slope, At(Vector3.Zero), out _, out _));
            Assert.True(ShapePairs.ComputePenetration(ball, At(start + direction * (distance + 0.003f)), slope, At(Vector3.Zero), out _, out _));
            Assert.True(Vector3.Dot(normal, direction) < 0f);
        }
        Assert.True(hits > 100, $"only {hits} hits");
    }
}
