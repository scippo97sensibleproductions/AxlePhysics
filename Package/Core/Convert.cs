using System.Numerics; using System.Runtime.CompilerServices; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Reinterprets vectors at the native boundary. No axis is flipped: Unity coordinates go in unchanged.</summary>
internal static unsafe class Convert
{
    public static Vec3 ToVec3(this Vector3 v) => Unsafe.BitCast<Vector3, Vec3>(v);
    public static RVec3 ToRVec3(this Vector3 v) => Unsafe.BitCast<Vector3, RVec3>(v);
    public static Quat ToQuat(this Quaternion q) => Unsafe.BitCast<Quaternion, Quat>(q);
    public static Vector3 ToNumerics(this Vec3 v) => Unsafe.BitCast<Vec3, Vector3>(v);
    public static Vector3 ToNumerics(this RVec3 v) => Unsafe.BitCast<RVec3, Vector3>(v);
    public static Quaternion ToNumerics(this Quat q) => Unsafe.BitCast<Quat, Quaternion>(q);
    public static Mat44 ToMat44(Vector3 position, Quaternion rotation)
    { Vec3 p = position.ToVec3(); Quat q = rotation.ToQuat(); Mat44 m; JoltPhysics.Mat44_RotationTranslation(&m, &q, &p); return m; }
}
