using System.Numerics;
namespace AxlePhysics;

/// <summary>A body in one world. The default value is not valid; use <see cref="None"/>.</summary>
public readonly record struct BodyId(uint Value)
{
    public static readonly BodyId None = new(0xFFFFFFFF);
    public bool IsValid => Value != 0xFFFFFFFF;
    /// <summary>Slot in the body table, without the sequence number.</summary>
    internal int Index => (int)(Value & 0x7FFFFF);
}
/// <summary>Caller-chosen id of one collider. Zero means "no collider".</summary>
public readonly record struct ColliderId(uint Value);
public enum BodyKind { Static, Kinematic, Dynamic }
/// <summary>Same meaning as Unity's ForceMode.</summary>
public enum ForceKind { Force, Acceleration, Impulse, VelocityChange }
/// <summary>Frozen axes, world space.</summary>
[System.Flags] public enum FrozenAxes { None = 0, MoveX = 1, MoveY = 2, MoveZ = 4, TurnX = 8, TurnY = 16, TurnZ = 32 }
public readonly record struct Pose(Vector3 Position, Quaternion Rotation);

public struct RayHit { public BodyId Body; public ColliderId Collider; public Vector3 Point, Normal; public float Distance; /* Jolt's id of the hit part, for ShapeTools.TriangleIndex */ public uint SubShape; }
/// <summary>Layers is a 32-bit mask of layers to test, as in Unity.</summary>
public struct QueryFilter { public uint Layers; public bool HitSensors; public bool HitBackFaces;
    public static readonly QueryFilter Everything = new() { Layers = 0xFFFFFFFF, HitSensors = true }; }

public struct ContactPoint { public Vector3 Point, Normal; public float Separation; }
/// <summary>One contact manifold, copied from a worker thread. Normal points from B to A. Velocities are from before the solver ran.</summary>
public struct ContactRecord
{
    public BodyId BodyA, BodyB; public ColliderId ColliderA, ColliderB; public uint SubShapeA, SubShapeB;
    public bool Added, Sensor; public int PointCount; public ContactPoint P0, P1, P2, P3;
    public Vector3 VelocityA, VelocityB, AngularVelocityA, AngularVelocityB;
}
public enum ContactPhase { Enter, Stay, Exit }
