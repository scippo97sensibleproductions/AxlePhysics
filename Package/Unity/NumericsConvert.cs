using System.Runtime.CompilerServices;
using N = System.Numerics;
using U = UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Unity and System.Numerics store vectors and quaternions alike, so conversion only renames the type.</summary>
internal static class NumericsConvert
{
    public static N.Vector3 ToCore(this U.Vector3 v) => Unsafe.As<U.Vector3, N.Vector3>(ref v);
    public static U.Vector3 ToUnity(this N.Vector3 v) => Unsafe.As<N.Vector3, U.Vector3>(ref v);
    public static N.Quaternion ToCore(this U.Quaternion q) => Unsafe.As<U.Quaternion, N.Quaternion>(ref q);
    public static U.Quaternion ToUnity(this N.Quaternion q) => Unsafe.As<N.Quaternion, U.Quaternion>(ref q);
    /// <summary>Inverse of a unit quaternion. Unity's own goes through native code, which is slower and does not run in our tests.</summary>
    public static U.Quaternion Inverted(this U.Quaternion q) => new(-q.x, -q.y, -q.z, q.w);
    /// <summary>Closest point in the box, for the same reason.</summary>
    public static U.Vector3 Nearest(this U.Bounds box, U.Vector3 p) => U.Vector3.Max(box.min, U.Vector3.Min(box.max, p));
}
