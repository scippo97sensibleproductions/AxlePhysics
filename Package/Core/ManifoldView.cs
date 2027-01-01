using System;
using System.Numerics;
namespace AxlePhysics;

/// <summary>Reads and writes a Jolt contact manifold directly from memory.</summary>
internal readonly unsafe struct ManifoldView
{
    // Jolt manifold layout in bytes; the layout test guards these offsets against Jolt updates.
    const int BaseOffsetBytes = 0;
    const int WorldNormalBytes = 16;
    const int PenetrationDepthBytes = 32;
    const int SubShapeId1Bytes = 36;
    const int SubShapeId2Bytes = 40;
    const int PointCountBytes = 48;
    const int PointsOn1Bytes = 64;
    const int PointsOn2Bytes = 1104;
    const int PointStrideBytes = 16;

    readonly byte* _base;
    internal ManifoldView(IntPtr manifold) => _base = (byte*)manifold.ToPointer();

    public Vector3 BaseOffset => *(Vector3*)(_base + BaseOffsetBytes);
    /// <summary>Jolt's normal, from body 1 to body 2; ours is its negative.</summary>
    public Vector3 JoltNormal => *(Vector3*)(_base + WorldNormalBytes);
    public Vector3 Normal => -JoltNormal;
    public float PenetrationDepth => *(float*)(_base + PenetrationDepthBytes);
    public float Separation => -PenetrationDepth;
    public uint SubShapeId1 => *(uint*)(_base + SubShapeId1Bytes);
    public uint SubShapeId2 => *(uint*)(_base + SubShapeId2Bytes);
    public uint PointCount => *(uint*)(_base + PointCountBytes);

    public Vector3 ReadOn1(int i) => BaseOffset + *(Vector3*)(_base + PointsOn1Bytes + i * PointStrideBytes);
    public Vector3 ReadOn2(int i) => BaseOffset + *(Vector3*)(_base + PointsOn2Bytes + i * PointStrideBytes);
    public void WriteOn1(int i, Vector3 world) => *(Vector3*)(_base + PointsOn1Bytes + i * PointStrideBytes) = world - BaseOffset;
    public void WriteOn2(int i, Vector3 world) => *(Vector3*)(_base + PointsOn2Bytes + i * PointStrideBytes) = world - BaseOffset;
    public void WriteJoltNormal(Vector3 normal) => *(Vector3*)(_base + WorldNormalBytes) = normal;

    public Vector3 GetPoint(int i) => (ReadOn1(i) + ReadOn2(i)) * 0.5f;
    public float GetSeparation(int i) => Vector3.Dot(ReadOn2(i) - ReadOn1(i), JoltNormal);
}
