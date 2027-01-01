using System; using System.Numerics; using Xunit;
namespace AxlePhysics.Tests;

public sealed class TerrainShapesTests
{
    static float[] Hills(int n) { var h = new float[n * n]; for (int i = 0; i < h.Length; i++) h[i] = 0.5f + 0.3f * MathF.Sin(i % n * 0.4f) * MathF.Cos(i / n * 0.3f); return h; }

    [Theory] [InlineData(false)] [InlineData(true)]
    public void RaysHitTheSampledHeights(bool withHole)
    {
        JoltRuntime.Acquire();
        const int N = 33; float[] h = Hills(N); var size = new Vector3(64, 20, 128); bool[] solid = null;
        if (withHole) { solid = new bool[(N - 1) * (N - 1)]; Array.Fill(solid, true); solid[5 * (N - 1) + 9] = false; }
        IntPtr shape = TerrainShapes.Ground(h, N, size, solid); var pose = new Pose(new Vector3(100, -5, 200), Quaternion.Identity);
        bool Down(float x, float z, out RayHit hit) => ShapePairs.Raycast(shape, pose, pose.Position + new Vector3(x, 50, z), -Vector3.UnitY, 100, out hit);
        for (int z = 1; z < N - 1; z += 3)
            for (int x = 1; x < N - 1; x += 3)
            {
                Assert.True(Down(x * 2 + 0.001f, z * 4 + 0.001f, out RayHit hit), $"{x}, {z}");
                Assert.InRange(hit.Point.Y - (h[z * N + x] * 20 - 5), -0.01f, 0.01f); Assert.True(hit.Normal.Y > 0);
            }
        Assert.Equal(!withHole, Down(9.5f * 2, 5.5f * 4, out _)); // only that one cell is open
        Assert.True(Down(10.5f * 2, 5.5f * 4, out _)); Assert.True(Down(8.5f * 2, 5.5f * 4, out _));
        Assert.True(Down(63.9f, 127.9f, out _)); Assert.False(Down(64.5f, 20, out _)); Assert.False(Down(-0.5f, 20, out _)); // nothing beyond the edge
        ShapeTools.Release(shape); JoltRuntime.Release();
    }

    [Fact] public void BoxesRestOnFlatGround()
    {
        using var w = new TestWorld(); var h = new float[65 * 65]; Array.Fill(h, 0.25f);
        w.Add(new ColliderId(1), TerrainShapes.Ground(h, 65, new Vector3(64, 8, 64)), Vector3.Zero, BodyKind.Static);
        BodyId box = w.Box(new ColliderId(2), new Vector3(0.5f), new Vector3(20.3f, 4, 30.7f), BodyKind.Dynamic), ball = w.Ball(new ColliderId(3), 0.5f, new Vector3(40.5f, 4, 30.5f));
        w.Step(150); Assert.InRange(w.PositionOf(box).Y, 2.47f, 2.51f); Assert.InRange(w.PositionOf(ball).Y, 2.47f, 2.51f);
    }

    [Fact] public void BadInputIsRefused()
    {
        Assert.Throws<ArgumentException>(() => TerrainShapes.Ground(new float[10], 33, Vector3.One));
        Assert.Throws<ArgumentException>(() => TerrainShapes.Ground(new float[33 * 33], 33, new Vector3(1, 0, 1)));
        Assert.Throws<ArgumentException>(() => TerrainShapes.Ground(new float[33 * 33], 33, Vector3.One, new bool[4]));
    }
}
