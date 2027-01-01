using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>One placed collider shape.</summary>
public struct CompoundPart { public IntPtr Shape; public Vector3 Position; public Quaternion Rotation; }

/// <summary>Root goes to the body, Compound to ColliderMap.Set.</summary>
public readonly record struct BodyShape(IntPtr Root, IntPtr Compound);

/// <summary>Builds one body shape from several placed collider shapes.</summary>
public static class CompoundBuilder
{
    public static unsafe BodyShape Build(ReadOnlySpan<CompoundPart> parts, Vector3? centerOfMass = null)
    {
        if (parts.Length == 0) throw new ArgumentException("At least one part is required.", nameof(parts));

        // Jolt does not check: an empty pointer in here takes the whole process down.
        foreach (ref readonly CompoundPart part in parts)
            if (part.Shape == IntPtr.Zero) throw new ArgumentException("A part has no shape.", nameof(parts));

        IntPtr root, compound;
        if (parts.Length == 1)
        {
            ref readonly CompoundPart part = ref parts[0];
            compound = IntPtr.Zero;
            if (part.Position == Vector3.Zero && part.Rotation == Quaternion.Identity)
            {
                root = part.Shape;
                JoltPhysics.Shape_AddRef(root);
            }
            else
            {
                root = JoltPhysics.RotatedTranslatedShape_Create(part.Position.ToVec3(), part.Rotation.ToQuat(), part.Shape);
            }
        }
        else
        {
            Span<CompoundShapeSubShape> subShapes = parts.Length <= 128 ? stackalloc CompoundShapeSubShape[parts.Length] : new CompoundShapeSubShape[parts.Length];
            for (int i = 0; i < parts.Length; i++)
            {
                ref readonly CompoundPart part = ref parts[i];
                subShapes[i] = new CompoundShapeSubShape
                {
                    Position = part.Position.ToVec3(),
                    Rotation = part.Rotation.ToQuat(),
                    Shape = part.Shape,
                    UserData = (uint)i
                };
            }
            fixed (CompoundShapeSubShape* p = subShapes)
                compound = JoltPhysics.StaticCompoundShape_Create(p, parts.Length);
            root = compound;
        }
        if (root == IntPtr.Zero) throw new InvalidOperationException($"Jolt could not build the body shape: {JoltRuntime.LastError()}");

        if (centerOfMass is Vector3 requested)
        {
            Vector3 current = JoltPhysics.Shape_GetCenterOfMass(root).ToNumerics();
            IntPtr wrapped = JoltPhysics.OffsetCenterOfMassShape_Create(root, (requested - current).ToVec3());
            JoltPhysics.Shape_Release(root);
            root = wrapped;
        }
        return new BodyShape(root, compound);
    }
}
