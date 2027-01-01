#if UNITY_EDITOR
using UnityEditor;
using UnityEngine;

namespace AxlePhysics.Unity.Editor;

/// <summary>Draws AxlePhysics colliders in the Scene view, like Unity draws its own.</summary>
public static class ColliderGizmos
{
    const int Segments = 24;

    static readonly Color drawColor = new Color(0.57f, 0.96f, 0.54f, 0.75f);

    static Vector3 Scale(Vector3 v, Vector3 s) => new Vector3(v.x * s.x, v.y * s.y, v.z * s.z);

    static Color GizmoColor(Collider c)
    {
        Color color = drawColor;
        // enabled means the collider takes part in the world; the gizmo type does not change the meaning here
        if (!c.enabled) color.a = 0.35f;
        return color;
    }

    [DrawGizmo(GizmoType.InSelectionHierarchy | GizmoType.Pickable)]
    static void DrawBox(BoxCollider c, GizmoType type)
    {
        Matrix4x4 oldMatrix = Gizmos.matrix;
        Color oldColor = Gizmos.color;
        Gizmos.matrix = c.transform.localToWorldMatrix;
        Gizmos.color = GizmoColor(c);
        Gizmos.DrawWireCube(c.m_Center, c.m_Size);
        Gizmos.matrix = oldMatrix;
        Gizmos.color = oldColor;
    }

    [DrawGizmo(GizmoType.InSelectionHierarchy | GizmoType.Pickable)]
    static void DrawSphere(SphereCollider c, GizmoType type)
    {
        Transform t = c.transform;
        Vector3 scale = t.lossyScale;
        float radius = c.m_Radius * Mathf.Max(Mathf.Abs(scale.x), Mathf.Abs(scale.y), Mathf.Abs(scale.z));
        Vector3 center = Scale(c.m_Center, scale);
        Vector3 position = t.position + t.rotation * center;

        Matrix4x4 oldMatrix = Gizmos.matrix;
        Color oldColor = Gizmos.color;
        Gizmos.matrix = Matrix4x4.TRS(position, t.rotation, Vector3.one);
        Gizmos.color = GizmoColor(c);
        Gizmos.DrawWireSphere(Vector3.zero, radius);
        Gizmos.matrix = oldMatrix;
        Gizmos.color = oldColor;
    }

    [DrawGizmo(GizmoType.InSelectionHierarchy | GizmoType.Pickable)]
    static void DrawCapsule(CapsuleCollider c, GizmoType type)
    {
        Transform t = c.transform;
        Vector3 scale = t.lossyScale;

        int axis = c.m_Direction;
        if (axis < 0 || axis > 2)
        {
            Debug.LogError($"CapsuleCollider direction {axis} is not 0, 1 or 2.", c);
            return;
        }

        float lengthScale = Mathf.Abs(axis == 0 ? scale.x : axis == 1 ? scale.y : scale.z);
        float radiusScale = Mathf.Max(
            Mathf.Abs(axis == 0 ? scale.y : scale.x),
            Mathf.Abs(axis == 2 ? scale.y : scale.z));
        float length = c.m_Height * lengthScale;
        float radius = c.m_Radius * radiusScale;

        Color oldColor = Gizmos.color;
        Gizmos.color = GizmoColor(c);
        if (length < 2f * radius)
        {
            // height now means a full 2*radius sphere of that radius
            if (axis == 0)
            {
                Vector3 n = new Vector3(1f, 0f, 0f);
                DrawSphereAtOffset(c, t, n, radius);
            }
            else if (axis == 1)
            {
                Vector3 n = new Vector3(0f, 1f, 0f);
                DrawSphereAtOffset(c, t, n, radius);
            }
            else
            {
                Vector3 n = new Vector3(0f, 0f, 1f);
                DrawSphereAtOffset(c, t, n, radius);
            }
            Gizmos.color = oldColor;
            return;
        }

        Vector3 direction =
            axis == 0 ? Vector3.right :
            axis == 1 ? Vector3.up :
            Vector3.forward;
        Vector3 centerLocal = Scale(c.m_Center, scale);
        Vector3 centerWorld = t.position + t.rotation * centerLocal;
        Vector3 axisWorld = t.rotation * direction;
        float half = length * 0.5f - radius; // to the centres of the end spheres

        Vector3 topCenter = centerWorld + axisWorld * half;
        Vector3 bottomCenter = centerWorld - axisWorld * half;

        // orthonormal basis around the capsule axis, in the collider's scaled space
        Vector3 uLocal = axis == 0 ? Vector3.up : Vector3.right;
        Vector3 vLocal = axis == 2 ? Vector3.up : Vector3.forward;
        Vector3 u = (t.rotation * Scale(uLocal, scale)).normalized;
        Vector3 v = (t.rotation * Scale(vLocal, scale)).normalized;

        // side lines at the four basis directions
        Gizmos.DrawLine(topCenter + u * radius, bottomCenter + u * radius);
        Gizmos.DrawLine(topCenter - u * radius, bottomCenter - u * radius);
        Gizmos.DrawLine(topCenter + v * radius, bottomCenter + v * radius);
        Gizmos.DrawLine(topCenter - v * radius, bottomCenter - v * radius);

        // full circles at the two hemisphere centres, perpendicular to the axis
        DrawCircle(topCenter, u, v, radius);
        DrawCircle(bottomCenter, u, v, radius);

        // half circles joining the ends of each full circle through the cap tips
        DrawHalfCircle(topCenter, u, v, axisWorld, radius, true);
        DrawHalfCircle(topCenter, v, u, axisWorld, radius, true);
        DrawHalfCircle(bottomCenter, u, v, axisWorld, radius, false);
        DrawHalfCircle(bottomCenter, v, u, axisWorld, radius, false);

        Gizmos.color = oldColor;
    }

    static void DrawSphereAtOffset(Collider c, Transform t, Vector3 directionLocal, float radius)
    {
        // centre is the collider centre, scaled and rotated into world space
        Vector3 center = t.position + t.rotation * Scale(GetCenterLocal(c), t.lossyScale);
        Matrix4x4 oldMatrix = Gizmos.matrix;
        Gizmos.matrix = Matrix4x4.TRS(center, t.rotation, Vector3.one);
        Gizmos.DrawWireSphere(Vector3.zero, radius);
        Gizmos.matrix = oldMatrix;
    }

    static Vector3 GetCenterLocal(Collider c)
    {
        if (c is CapsuleCollider capsule) return capsule.m_Center;
        if (c is SphereCollider sphere) return sphere.m_Center;
        if (c is BoxCollider box) return box.m_Center;
        return Vector3.zero;
    }

    static void DrawCircle(Vector3 center, Vector3 a, Vector3 b, float radius)
    {
        Vector3 prev = center + a * radius;
        for (int i = 1; i <= Segments; i++)
        {
            float angle = i * (2f * Mathf.PI / Segments);
            Vector3 next = center + (a * Mathf.Cos(angle) + b * Mathf.Sin(angle)) * radius;
            Gizmos.DrawLine(prev, next);
            prev = next;
        }
    }

    static void DrawHalfCircle(Vector3 center, Vector3 a, Vector3 b, Vector3 axis, float radius, bool top)
    {
        float sign = top ? 1f : -1f;
        Vector3 prev = center + a * radius;
        for (int i = 1; i <= Segments; i++)
        {
            // half circle: from prev around through the cap tip to the opposite side
            float angle = i * (Mathf.PI / Segments);
            Vector3 point = center + (a * Mathf.Cos(angle) + axis * sign * Mathf.Sin(angle)) * radius;
            Gizmos.DrawLine(prev, point);
            prev = point;
        }
    }

    [DrawGizmo(GizmoType.InSelectionHierarchy | GizmoType.Pickable)]
    static void DrawMesh(MeshCollider c, GizmoType type)
    {
        Mesh mesh = c.m_Mesh;
        if (mesh == null) return;
        Transform t = c.transform;

        Matrix4x4 oldMatrix = Gizmos.matrix;
        Color oldColor = Gizmos.color;
        Gizmos.color = GizmoColor(c);

        for (int i = 0; i < mesh.subMeshCount; i++)
            Gizmos.DrawWireMesh(mesh, i, t.position, t.rotation, t.lossyScale);

        Gizmos.matrix = oldMatrix;
        Gizmos.color = oldColor;
    }
}
#endif
