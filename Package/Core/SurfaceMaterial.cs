using System;
namespace AxlePhysics;

/// <summary>How two materials' friction or bounce combine; numeric order is priority, higher wins.</summary>
public enum CombineMode { Average, Minimum, Multiply, Maximum }

/// <summary>A pair of surface properties combined by Unity's rules; see <see cref="Friction"/> for the single Jolt value.</summary>
public readonly record struct SurfaceMaterial(float StaticFriction, float DynamicFriction, float Bounce, CombineMode FrictionCombine, CombineMode BounceCombine)
{
    /// <summary>Unity's default material: 0.6 / 0.6 / 0, combining by average.</summary>
    public static readonly SurfaceMaterial Default = new(0.6f, 0.6f, 0f, CombineMode.Average, CombineMode.Average);

    /// <summary>One friction for Jolt: static kind below 0.05 m/s slip, dynamic kind from 0.2 m/s, linear in between.</summary>
    public static float Friction(in SurfaceMaterial a, in SurfaceMaterial b, float slipSpeed)
    {
        CombineMode mode = a.FrictionCombine >= b.FrictionCombine ? a.FrictionCombine : b.FrictionCombine;
        float stat = Combine(a.StaticFriction, b.StaticFriction, mode);
        float dyn = Combine(a.DynamicFriction, b.DynamicFriction, mode);
        float slip = Clean(slipSpeed);
        float t = slip <= 0.05f ? 0f : slip >= 0.2f ? 1f : (slip - 0.05f) / 0.15f;
        return Clean(stat + (dyn - stat) * t);
    }

    /// <summary>Combined bounce, clamped to 0..1.</summary>
    public static float Restitution(in SurfaceMaterial a, in SurfaceMaterial b)
    {
        CombineMode mode = a.BounceCombine >= b.BounceCombine ? a.BounceCombine : b.BounceCombine;
        float r = Combine(a.Bounce, b.Bounce, mode);
        return r <= 0f ? 0f : r >= 1f ? 1f : r;
    }

    static float Combine(float x, float y, CombineMode mode)
    {
        x = Clean(x); y = Clean(y);
        float r = mode switch
        {
            CombineMode.Minimum => MathF.Min(x, y),
            CombineMode.Multiply => x * y,
            CombineMode.Maximum => MathF.Max(x, y),
            _ => (x + y) * 0.5f,
        };
        return Clean(r);
    }

    // Unknown enum values from a cast are read as Average by the switch above.
    static float Clean(float v) => float.IsNaN(v) ? 0f : v < 0f ? 0f : v;
}
