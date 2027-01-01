using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Box, sphere and capsule shapes in Unity size conventions; the caller owns the returned shape.</summary>
public static class PrimitiveShapes
{
    const float MinSize = 0.001f;

    public static IntPtr Box(Vector3 size) => Box(size, 0.02f);
    /// <summary>Jolt rounds a box's edges a little, which a simulation needs; this one keeps them, for exact geometry.</summary>
    public static IntPtr SharpBox(Vector3 size) => Box(size, 0f);

    static IntPtr Box(Vector3 size, float maxConvexRadius)
    {
        float sx = Math.Max(Math.Abs(Checked(size.X, nameof(size))), MinSize);
        float sy = Math.Max(Math.Abs(Checked(size.Y, nameof(size))), MinSize);
        float sz = Math.Max(Math.Abs(Checked(size.Z, nameof(size))), MinSize);
        Vector3 half = new(sx * 0.5f, sy * 0.5f, sz * 0.5f);
        float smallestHalf = Math.Min(half.X, Math.Min(half.Y, half.Z));
        float convexRadius = Math.Min(maxConvexRadius, 0.25f * smallestHalf);
        IntPtr shape = JoltPhysics.BoxShape_Create(half.ToVec3(), convexRadius);
        if (shape == IntPtr.Zero)
            throw new InvalidOperationException($"Jolt failed to create a box shape: {JoltRuntime.LastError()}");
        return shape;
    }

    public static IntPtr Sphere(float radius)
    {
        float r = Math.Max(Checked(radius, nameof(radius)), MinSize);
        IntPtr shape = JoltPhysics.SphereShape_Create(r);
        if (shape == IntPtr.Zero)
            throw new InvalidOperationException($"Jolt failed to create a sphere shape: {JoltRuntime.LastError()}");
        return shape;
    }

    public static IntPtr Capsule(float height, float radius, int axis)
    {
        Checked(height, nameof(height));
        if (axis < 0 || axis > 2)
            throw new ArgumentOutOfRangeException(nameof(axis), axis, "Axis must be 0 (X), 1 (Y) or 2 (Z).");
        float r = Math.Max(Checked(radius, nameof(radius)), MinSize);
        float halfCylinder = height * 0.5f - r;
        if (halfCylinder <= 0.0001f)
            return Sphere(r);
        IntPtr inner = JoltPhysics.CapsuleShape_Create(halfCylinder, r);
        if (inner == IntPtr.Zero)
            throw new InvalidOperationException($"Jolt failed to create a capsule shape: {JoltRuntime.LastError()}");
        if (axis == 1)
            return inner;
        Quaternion rotation = axis == 0
            ? Quaternion.CreateFromAxisAngle(Vector3.UnitZ, MathF.PI * 0.5f)
            : Quaternion.CreateFromAxisAngle(Vector3.UnitX, MathF.PI * 0.5f);
        IntPtr wrapped = JoltPhysics.RotatedTranslatedShape_Create(Vector3.Zero.ToVec3(), rotation.ToQuat(), inner);
        JoltPhysics.Shape_Release(inner);
        if (wrapped == IntPtr.Zero)
            throw new InvalidOperationException($"Jolt failed to rotate a capsule shape: {JoltRuntime.LastError()}");
        return wrapped;
    }

    static float Checked(float value, string paramName)
    {
        if (float.IsNaN(value) || float.IsInfinity(value))
            throw new ArgumentException($"Value must be finite, got {value}.", paramName);
        return value;
    }
}
