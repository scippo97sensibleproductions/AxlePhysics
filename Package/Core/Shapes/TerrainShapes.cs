using System;
using System.Buffers;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Ground shapes from a square height map; callable from any thread, the caller owns the returned shape.</summary>
public static class TerrainShapes
{
    /// <param name="heights">Heights from 0 to 1, row by row: index = z * samples + x.</param>
    /// <param name="samples">Samples along one side.</param>
    /// <param name="size">Width, height range and length in metres. The shape starts at the origin.</param>
    /// <param name="solid">One flag per cell, index = z * (samples - 1) + x; false is a hole. Empty when there are no holes.</param>
    public static unsafe IntPtr Ground(ReadOnlySpan<float> heights, int samples, Vector3 size, ReadOnlySpan<bool> solid = default)
    {
        int cells = samples - 1;
        if (samples < 5 || heights.Length != samples * samples) throw new ArgumentException($"{heights.Length} heights do not fill a square of {samples} samples; at least 5 per side are needed.", nameof(heights));
        if (!solid.IsEmpty && solid.Length != cells * cells) throw new ArgumentException($"{solid.Length} hole flags do not fit {cells} cells per side.", nameof(solid));
        if (!(size.X > 0f && size.Y > 0f && size.Z > 0f)) throw new ArgumentException($"The size {size} must be positive.", nameof(size));
        var scale = new Vector3(size.X / cells, size.Y, size.Z / cells);
        // A hole in Jolt's height field takes all four cells around a sample, so ground with holes becomes a triangle mesh.
        if (solid.Contains(false)) return WithHoles(heights, samples, scale, solid);

        fixed (float* p = heights)
        {
            IntPtr settings = JoltPhysics.HeightFieldShapeSettings_Create(p, default, scale.ToVec3(), (uint)samples);
            JoltPhysics.HeightFieldShapeSettings_SetBlockSize(settings, 4);
            JoltPhysics.HeightFieldShapeSettings_SetBitsPerSample(settings, 16); // 8 bits are off by millimetres on steep ground
            IntPtr shape = JoltPhysics.HeightFieldShapeSettings_CreateShape(settings);
            JoltPhysics.HeightFieldShapeSettings_Destroy(settings);
            return shape != IntPtr.Zero ? shape : throw new InvalidOperationException($"Jolt failed to create a height field: {JoltRuntime.LastError()}");
        }
    }

    static IntPtr WithHoles(ReadOnlySpan<float> heights, int samples, Vector3 scale, ReadOnlySpan<bool> solid)
    {
        int cells = samples - 1, filled = solid.Count(true);
        if (filled == 0) return IntPtr.Zero;
        // Keep only vertices a solid cell uses; the rest stays out of the mesh.
        int[] remap = ArrayPool<int>.Shared.Rent(heights.Length);
        Vector3[] vertices = null;
        int[] indices = null;
        try
        {
            remap.AsSpan(0, heights.Length).Fill(-1);
            int used = 0;
            for (int z = 0; z < cells; z++)
                for (int x = 0; x < cells; x++)
                {
                    if (!solid[z * cells + x]) continue;
                    int a = z * samples + x, b = a + samples, c = b + 1, d = a + 1; // same diagonal as Jolt's height field
                    used += Mark(remap, a, used); used += Mark(remap, b, used); used += Mark(remap, c, used); used += Mark(remap, d, used);
                }
            vertices = ArrayPool<Vector3>.Shared.Rent(used);
            indices = ArrayPool<int>.Shared.Rent(filled * 6);
            int n = 0;
            for (int i = 0; i < heights.Length; i++)
                if (remap[i] >= 0) vertices[remap[i]] = new Vector3(i % samples, heights[i], i / samples);
            for (int z = 0; z < cells; z++)
                for (int x = 0; x < cells; x++)
                {
                    if (!solid[z * cells + x]) continue;
                    int a = z * samples + x, b = a + samples, c = b + 1, d = a + 1; // same diagonal as Jolt's height field
                    indices[n++] = remap[a]; indices[n++] = remap[b]; indices[n++] = remap[c]; indices[n++] = remap[a]; indices[n++] = remap[c]; indices[n++] = remap[d];
                }
            return MeshShapes.Mesh(vertices.AsSpan(0, used), indices.AsSpan(0, filled * 6), scale);
        }
        finally
        {
            ArrayPool<int>.Shared.Return(remap);
            if (vertices != null) ArrayPool<Vector3>.Shared.Return(vertices);
            if (indices != null) ArrayPool<int>.Shared.Return(indices);
        }

        static int Mark(int[] remap, int vertex, int next)
        {
            if (remap[vertex] < 0) { remap[vertex] = next; return 1; }
            return 0;
        }
    }
}
