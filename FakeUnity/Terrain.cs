using System;
using System.Collections.Generic;

namespace UnityEngine;

/// <summary>Stand-in for UnityEngine.RectInt.</summary>
public struct RectInt
{
    public int x, y, width, height;

    public RectInt(int x, int y, int width, int height)
    {
        this.x = x;
        this.y = y;
        this.width = width;
        this.height = height;
    }
}

/// <summary>Subscribers learn about heightmap changes; synched means the data is on the CPU.</summary>
public static class TerrainCallbacks
{
    public delegate void HeightmapChangedCallback(Terrain terrain, RectInt heightRegion, bool synched);

    public static event HeightmapChangedCallback heightmapChanged;

    public delegate void TextureChangedCallback(Terrain terrain, string textureName, RectInt texelRegion, bool synched);

    public static event TextureChangedCallback textureChanged;

    internal static void RaiseTexture(Terrain terrain, string name, RectInt region, bool synched) => textureChanged?.Invoke(terrain, name, region, synched);

    internal static void Raise(Terrain terrain, RectInt region, bool synched) => heightmapChanged?.Invoke(terrain, region, synched);
}

/// <summary>Stand-in for UnityEngine.TerrainData.</summary>
public sealed class TerrainData : Object
{
    public static string HolesTextureName => "holes";

    static bool[,] SolidHoles(int r)
    {
        var holes = new bool[r, r];
        for (int z = 0; z < r; z++)
            for (int x = 0; x < r; x++)
                holes[z, x] = true;
        return holes;
    }

    float[,] _heights = new float[33, 33];
    bool[,] _holes = SolidHoles(32);
    int _heightmapResolution = 33;

    public int heightmapResolution
    {
        get => _heightmapResolution;
        set
        {
            _heightmapResolution = value;
            _heights = new float[value, value];
            _holes = SolidHoles(value - 1);
        }
    }

    public int holesResolution => _heightmapResolution - 1;

    public Vector3 size { get; set; }

    public float[,] GetHeights(int xBase, int yBase, int width, int height)
    {
        EnsureHeights();
        var result = new float[height, width];
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
                result[y, x] = _heights[yBase + y, xBase + x];
        return result;
    }

    public void SetHeights(int xBase, int yBase, float[,] heights)
    {
        if (heights is null) throw new ArgumentNullException(nameof(heights));
        EnsureHeights();
        // Argument is [z, x]: first dimension is the row (z/y), second is x.
        for (int y = 0; y < heights.GetLength(0); y++)
            for (int x = 0; x < heights.GetLength(1); x++)
                _heights[yBase + y, xBase + x] = heights[y, x];
        Terrain.NotifyChanged(this, new RectInt(xBase, yBase, heights.GetLength(1), heights.GetLength(0)));
    }

    public bool[,] GetHoles(int xBase, int yBase, int width, int height)
    {
        EnsureHoles();
        var result = new bool[height, width];
        for (int y = 0; y < height; y++)
            for (int x = 0; x < width; x++)
                result[y, x] = _holes[yBase + y, xBase + x];
        return result;
    }

    public void SetHoles(int xBase, int yBase, bool[,] holes)
    {
        if (holes is null) throw new ArgumentNullException(nameof(holes));
        EnsureHoles();
        for (int y = 0; y < holes.GetLength(0); y++)
            for (int x = 0; x < holes.GetLength(1); x++)
                _holes[yBase + y, xBase + x] = holes[y, x];
        Terrain.NotifyHolesChanged(this, new RectInt(xBase, yBase, holes.GetLength(1), holes.GetLength(0)));
    }

    void EnsureHeights()
    {
        if (_heights is null) _heights = new float[_heightmapResolution, _heightmapResolution];
    }

    void EnsureHoles()
    {
        if (_holes is null) _holes = SolidHoles(holesResolution);
        int r = holesResolution;
        if (_holes.GetLength(0) != r || _holes.GetLength(1) != r) _holes = SolidHoles(r);
    }
}

/// <summary>Stand-in for UnityEngine.Terrain.</summary>
public class Terrain : Behaviour
{
    static readonly List<Terrain> s_live = new();

    public TerrainData terrainData { get; set; }

    public Terrain()
    {
        // Find live terrains at call time; a destroyed entry must not linger.
        if (!s_live.Contains(this)) s_live.Add(this);
    }

    public static GameObject CreateTerrainGameObject(TerrainData terrainData)
    {
        var made = new GameObject("Terrain");
        made.AddComponent<Terrain>().terrainData = terrainData;
        made.AddComponent<BuiltInCollider>();
        return made;
    }

    internal static void NotifyChanged(TerrainData data, RectInt region)
    {
        foreach (Terrain t in LiveWith(data)) TerrainCallbacks.Raise(t, region, true);
    }

    internal static void NotifyHolesChanged(TerrainData data, RectInt region)
    {
        foreach (Terrain t in LiveWith(data)) TerrainCallbacks.RaiseTexture(t, TerrainData.HolesTextureName, region, true);
    }

    static List<Terrain> LiveWith(TerrainData data)
    {
        // Sweep in place: destroyed objects and terrains on destroyed GameObjects drop out.
        var targets = new List<Terrain>();
        for (int i = s_live.Count - 1; i >= 0; i--)
        {
            Terrain t = s_live[i];
            if (t is null || t.Destroyed || t.gameObject is null || t.gameObject.Destroyed || !(t.terrainData == data))
            {
                s_live.RemoveAt(i);
                continue;
            }
            targets.Add(t);
        }
        return targets;
    }
}
