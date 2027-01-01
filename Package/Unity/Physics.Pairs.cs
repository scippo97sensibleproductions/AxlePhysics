using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>The two-collider functions of Physics, on Jolt shapes without a world.</summary>
public static partial class Physics
{
    /// <summary>True when the colliders, placed at the given poses, overlap; direction moves colliderA out of colliderB by distance.</summary>
    public static bool ComputePenetration(Collider colliderA, Vector3 positionA, Quaternion rotationA, Collider colliderB, Vector3 positionB, Quaternion rotationB, out Vector3 direction, out float distance)
    {
        direction = Vector3.zero;
        distance = 0f;
        if (colliderA == null || colliderB == null)
            return false;
        if (colliderA.IsConcave && colliderB.IsConcave)
        {
            Debug.LogError("ComputePenetration is not supported for two concave colliders.", colliderA);
            return false;
        }
        if (!colliderA.TryGetShape(out IntPtr shapeA, out Vector3 offsetA, out Quaternion shapeRotationA))
            return false;
        if (!colliderB.TryGetShape(out IntPtr shapeB, out Vector3 offsetB, out Quaternion shapeRotationB))
            return false;
        Pose poseA = Collider.ShapePose(positionA, rotationA, offsetA, shapeRotationA);
        Pose poseB = Collider.ShapePose(positionB, rotationB, offsetB, shapeRotationB);
        if (!ShapePairs.ComputePenetration(shapeA, poseA, shapeB, poseB, out var coreDirection, out distance))
            return false;
        direction = coreDirection.ToUnity();
        return true;
    }

    /// <summary>
    /// Not in Unity: moves colliderA (convex) from its pose along direction until it touches colliderB. Much cheaper than stepping with ComputePenetration.
    /// Distance 0 means they touch or overlap at the start. Normal points from B towards A.
    /// </summary>
    public static bool ComputeSweep(Collider colliderA, Vector3 positionA, Quaternion rotationA, Vector3 direction, float maxDistance, Collider colliderB, Vector3 positionB, Quaternion rotationB, out float distance, out Vector3 normal)
    {
        distance = 0f; normal = Vector3.zero;
        float length = direction.magnitude;
        if (colliderA == null || colliderB == null || !(maxDistance > 0f) || !(length > 1e-6f) || !float.IsFinite(length)) return false;
        maxDistance = Mathf.Min(maxDistance, 100000f); // infinity times a direction would reach Jolt as NaN
        if (colliderA.IsConcave)
        {
            Debug.LogError("ComputeSweep cannot move a concave collider.", colliderA);
            return false;
        }
        if (!colliderA.TryGetShape(out IntPtr shapeA, out Vector3 offsetA, out Quaternion shapeRotationA) || !colliderB.TryGetShape(out IntPtr shapeB, out Vector3 offsetB, out Quaternion shapeRotationB)) return false;
        bool hit = ShapePairs.Sweep(shapeA, Collider.ShapePose(positionA, rotationA, offsetA, shapeRotationA), shapeB, Collider.ShapePose(positionB, rotationB, offsetB, shapeRotationB),
            (direction / length).ToCore(), maxDistance, out distance, out var coreNormal);
        normal = coreNormal.ToUnity();
        return hit;
    }

    /// <summary>The point on the collider, placed at the given pose, nearest to point.</summary>
    public static Vector3 ClosestPoint(Vector3 point, Collider collider, Vector3 position, Quaternion rotation)
    {
        if (collider == null)
            return point;
        if (collider.IsConcave)
        {
            Debug.LogError($"ClosestPoint is not supported for a concave collider on '{collider.name}'.", collider);
            return point;
        }
        if (!collider.TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion shapeRotation))
            return point;
        Pose pose = Collider.ShapePose(position, rotation, offset, shapeRotation);
        return ShapePairs.ClosestPoint(shape, pose, point.ToCore()).ToUnity();
    }
}
