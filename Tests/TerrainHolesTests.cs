using System;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Ground with a hole in the middle: the hole passes rays, everything else matches the unholed map.</summary>
public sealed class TerrainHolesTests
{
    const int N = 65;
    static readonly Vector3 Size = new(64f, 8f, 64f);

    static float[] Heights(int n)
    {
        var h = new float[n * n];
        for (int i = 0; i < h.Length; i++)
            h[i] = 0.5f + 0.3f * MathF.Sin(i % n * 0.4f) * MathF.Cos(i / n * 0.3f);
        return h;
    }

    static bool[] Solid(int n, params (int X, int Z)[] holes)
    {
        var s = new bool[(n - 1) * (n - 1)];
        Array.Fill(s, true);
        foreach ((int x, int z) in holes) s[z * (n - 1) + x] = false;
        return s;
    }

    static Pose At(Vector3 p) => new(p, Quaternion.Identity);

    static bool Down(IntPtr shape, float x, float z, out RayHit hit) =>
        ShapePairs.Raycast(shape, At(Vector3.Zero), new Vector3(x, 50f, z), -Vector3.UnitY, 100f, out hit);

    [Fact]
    public void RaysThroughTheHoleMissAndElsewhereMatchTheUnholedMap()
    {
        JoltRuntime.Acquire();
        float[] h = Heights(N);
        var holes = new bool[(N - 1) * (N - 1)];
        Array.Fill(holes, true);
        for (int z = 10; z < 20; z++)
            for (int x = 10; x < 20; x++)
                holes[z * (N - 1) + x] = false;
        IntPtr holed = TerrainShapes.Ground(h, N, Size, holes);
        IntPtr plain = TerrainShapes.Ground(h, N, Size);
        try
        {
            // Cell (x, z) spans [x, x+1] x [z, z+1] metres here: size 64 over 64 cells.
            for (int z = 10; z <= 19; z++)
                for (int x = 10; x <= 19; x++)
                    Assert.False(Down(holed, x + 0.5f, z + 0.5f, out _), $"hole centre ({x + 0.5f}, {z + 0.5f}) was hit");

            // On the cells right beside the rim, and everywhere else, the hit matches the plain map.
            float[] points = { 0.5f, 9.5f, 20.5f, 32.5f, 63.5f };
            foreach (float x in points)
                foreach (float z in points)
                {
                    bool plainHit = Down(plain, x, z, out RayHit plainHitInfo);
                    bool holedHit = Down(holed, x, z, out RayHit holedHitInfo);
                    Assert.Equal(plainHit, holedHit);
                    if (plainHit) Assert.True(MathF.Abs(holedHitInfo.Point.Y - plainHitInfo.Point.Y) <= 0.001f,
                        $"({x}, {z}): holed {holedHitInfo.Point.Y} vs plain {plainHitInfo.Point.Y}");
                }

            Assert.False(Down(holed, 64.5f, 32f, out _));
            Assert.False(Down(holed, -0.5f, 32f, out _));
        }
        finally
        {
            ShapeTools.Release(holed); ShapeTools.Release(plain); JoltRuntime.Release();
        }
    }

    [Fact]
    public void SingleSolidCellStillCooks()
    {
        JoltRuntime.Acquire();
        float[] h = Heights(33);
        bool[] solid = new bool[32 * 32];
        solid[16 * 32 + 16] = true;
        IntPtr shape = TerrainShapes.Ground(h, 33, new Vector3(32f, 8f, 32f), solid);
        try
        {
            Assert.True(Down(shape, 16.5f, 16.5f, out RayHit hit), "the one solid cell was not hit");
            Assert.True(hit.Normal.Y > 0f, $"normal {hit.Normal}");
            Assert.False(Down(shape, 15.5f, 16.5f, out _));
            Assert.False(Down(shape, 17.5f, 16.5f, out _));
            Assert.False(Down(shape, 16.5f, 15.5f, out _));
            Assert.False(Down(shape, 16.5f, 17.5f, out _));
        }
        finally
        {
            ShapeTools.Release(shape); JoltRuntime.Release();
        }
    }

    [Fact]
    public void SecondCookOfLargeMapWithHoleAllocatesUnder1MB()
    {
        JoltRuntime.Acquire();
        const int n = 513;
        float[] h = Heights(n);
        bool[] Solid()
        {
            var s = new bool[(n - 1) * (n - 1)];
            Array.Fill(s, true);
            s[256 * (n - 1) + 256] = false;
            return s;
        }
        try
        {
            IntPtr first = TerrainShapes.Ground(h, n, new Vector3(512f, 8f, 512f), Solid());
            ShapeTools.Release(first);
            bool[] solid = Solid();
            long before = GC.GetAllocatedBytesForCurrentThread();
            IntPtr second = TerrainShapes.Ground(h, n, new Vector3(512f, 8f, 512f), solid);
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            ShapeTools.Release(second);
            Assert.True(allocated < 1_000_000, $"second cook allocated {allocated} bytes");
        }
        finally
        {
            JoltRuntime.Release();
        }
    }
}
