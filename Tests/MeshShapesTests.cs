using System;
using System.Numerics;
using System.Threading.Tasks;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Convex hull and mesh shapes: holding balls, mirrored scale, bounds, degenerate triangles and parallel creation.</summary>
public class MeshShapesTests
{
    static Vector3[] CubeCorners() => new[]
    {
        new Vector3(-1, -1, -1), new Vector3(1, -1, -1), new Vector3(1, 1, -1), new Vector3(-1, 1, -1),
        new Vector3(-1, -1, 1), new Vector3(1, -1, 1), new Vector3(1, 1, 1), new Vector3(-1, 1, 1),
    };

    // Quad in the XZ plane at y = 0; both triangles have cross(b-a, c-a) = +Y.
    static readonly Vector3[] QuadVertices =
    {
        new(-1, 0, -1), new(1, 0, -1), new(1, 0, 1), new(-1, 0, 1),
    };
    static readonly int[] QuadIndices = { 0, 2, 1, 0, 3, 2 };

    static float BallRestYOnQuad(Vector3 scale)
    {
        using var w = new TestWorld();
        IntPtr mesh = MeshShapes.Mesh(QuadVertices, QuadIndices, scale);
        w.Add(new ColliderId(1), mesh, default, BodyKind.Static);
        BodyId ball = w.Ball(new ColliderId(2), 0.3f, new Vector3(0, 3, 0));
        w.Step(300);
        return w.PositionOf(ball).Y;
    }

    [Fact]
    public void HullOfCubeHoldsBall()
    {
        using var w = new TestWorld();
        IntPtr hull = MeshShapes.ConvexHull(CubeCorners(), Vector3.One);
        w.Add(new ColliderId(1), hull, default, BodyKind.Static);
        BodyId ball = w.Ball(new ColliderId(2), 0.3f, new Vector3(0, 3, 0));
        w.Step(300);
        Vector3 p = w.PositionOf(ball);
        Assert.True(p.Y > 1.1f && p.Y < 1.5f, $"ball rests at y = {p.Y}, expected about 1.3 on top of the hull");
        Assert.True(Math.Abs(p.X) < 0.2f && Math.Abs(p.Z) < 0.2f, $"ball drifted to ({p.X}, {p.Z})");
    }

    [Fact]
    public void MeshQuadHoldsBall()
    {
        float y = BallRestYOnQuad(Vector3.One);
        Assert.True(y > 0.1f && y < 0.5f, $"ball rests at y = {y}, expected about 0.3 on the quad");
    }

    [Fact]
    public void MeshQuadWithMirroredScaleStillHoldsBall()
    {
        float y = BallRestYOnQuad(new Vector3(-1, 1, 1));
        Assert.True(y > 0.1f && y < 0.5f, $"ball rests at y = {y}, expected about 0.3 on the mirrored quad");
    }

    [Fact]
    public void Scale2DoublesTheBounds()
    {
        using var w = new TestWorld();

        IntPtr mesh1 = MeshShapes.Mesh(QuadVertices, QuadIndices, Vector3.One);
        IntPtr mesh2 = MeshShapes.Mesh(QuadVertices, QuadIndices, new Vector3(2, 2, 2));
        AABox m1 = JoltPhysics.Shape_GetLocalBounds(mesh1);
        AABox m2 = JoltPhysics.Shape_GetLocalBounds(mesh2);
        Assert.Equal(2f * (m1.Max.X - m1.Min.X), m2.Max.X - m2.Min.X, precision: 3);
        Assert.Equal(2f * (m1.Max.Z - m1.Min.Z), m2.Max.Z - m2.Min.Z, precision: 3);
        JoltPhysics.Shape_Release(mesh1);
        JoltPhysics.Shape_Release(mesh2);

        IntPtr hull1 = MeshShapes.ConvexHull(CubeCorners(), Vector3.One);
        IntPtr hull2 = MeshShapes.ConvexHull(CubeCorners(), new Vector3(2, 2, 2));
        AABox h1 = JoltPhysics.Shape_GetLocalBounds(hull1);
        AABox h2 = JoltPhysics.Shape_GetLocalBounds(hull2);
        float ratio = (h2.Max.X - h2.Min.X) / (h1.Max.X - h1.Min.X);
        Assert.True(Math.Abs(ratio - 2f) < 0.2f, $"hull bounds ratio = {ratio}, expected about 2");
        JoltPhysics.Shape_Release(hull1);
        JoltPhysics.Shape_Release(hull2);
    }

    [Fact]
    public void DegenerateTrianglesAreSkipped()
    {
        using var w = new TestWorld();
        // The third triangle repeats a vertex, so its area is zero and it must be skipped.
        int[] indices = { 0, 2, 1, 0, 3, 2, 0, 0, 1 };
        IntPtr mesh = MeshShapes.Mesh(QuadVertices, indices, Vector3.One);
        Assert.NotEqual(IntPtr.Zero, mesh);
        w.Add(new ColliderId(1), mesh, default, BodyKind.Static);
        BodyId ball = w.Ball(new ColliderId(2), 0.3f, new Vector3(0, 3, 0));
        w.Step(300);
        float y = w.PositionOf(ball).Y;
        Assert.True(y > 0.1f && y < 0.5f, $"ball rests at y = {y}, expected about 0.3 on the quad");

        // Nothing but a degenerate triangle leaves no triangles at all.
        Assert.Throws<ArgumentException>(() => MeshShapes.Mesh(
            new[] { new Vector3(0, 0, 0), new Vector3(1, 0, 0), new Vector3(2, 0, 0) },
            new[] { 0, 1, 2 }, Vector3.One));
    }

    [Fact]
    public void BadIndexThrows()
    {
        using var w = new TestWorld();
        Assert.Throws<ArgumentException>(() => MeshShapes.Mesh(QuadVertices, new[] { 0, 1, 4 }, Vector3.One));
        Assert.Throws<ArgumentException>(() => MeshShapes.Mesh(QuadVertices, new[] { 0, 1, -1 }, Vector3.One));
    }

    [Fact]
    public void HullWithFewerThan4PointsThrows()
    {
        using var w = new TestWorld();
        Assert.Throws<ArgumentException>(() => MeshShapes.ConvexHull(
            new[] { Vector3.Zero, Vector3.UnitX, Vector3.UnitY }, Vector3.One));
    }

    [Fact]
    public void ParallelHullsAreAllValid()
    {
        using var w = new TestWorld();
        Vector3[] corners = CubeCorners();
        var shapes = new IntPtr[32];
        Parallel.For(0, 32, i => shapes[i] = MeshShapes.ConvexHull(corners, Vector3.One));
        foreach (IntPtr shape in shapes)
        {
            Assert.NotEqual(IntPtr.Zero, shape);
            AABox b = JoltPhysics.Shape_GetLocalBounds(shape);
            Assert.True(b.Max.X > b.Min.X && b.Max.Y > b.Min.Y && b.Max.Z > b.Min.Z,
                $"hull bounds ({b.Min.X}, {b.Min.Y}, {b.Min.Z})..({b.Max.X}, {b.Max.Y}, {b.Max.Z})");
            JoltPhysics.Shape_Release(shape);
        }
    }
}
