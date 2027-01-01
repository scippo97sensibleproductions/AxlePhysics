using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>GameObject.CreatePrimitive with our colliders. Unity's own version adds colliders of its built-in physics, which this engine never sees.</summary>
public static class PhysicsPrimitives
{
    public static GameObject Create(PrimitiveType type)
    {
        GameObject made = GameObject.CreatePrimitive(type);
        foreach (Component part in made.GetComponents<Component>())
        {
            // Everything besides these is Unity's collider; its type is not named, so this layer needs no reference to Unity's physics.
            if (part is Transform or MeshFilter or Renderer) continue;
            if (Application.isPlaying) Object.Destroy(part); else Object.DestroyImmediate(part);
        }
        switch (type)
        {
            case PrimitiveType.Cube: made.AddComponent<BoxCollider>(); break;
            case PrimitiveType.Sphere: made.AddComponent<SphereCollider>(); break;
            case PrimitiveType.Capsule:
            case PrimitiveType.Cylinder:
                CapsuleCollider capsule = made.AddComponent<CapsuleCollider>();
                capsule.radius = 0.5f; capsule.height = 2f;
                break;
            default: made.AddComponent<MeshCollider>().sharedMesh = made.GetComponent<MeshFilter>().sharedMesh; break;
        }
        return made;
    }
}
