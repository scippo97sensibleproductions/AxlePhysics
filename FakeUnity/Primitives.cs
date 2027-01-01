namespace UnityEngine;

public sealed class MeshFilter : Component { public Mesh sharedMesh; }
public class Renderer : Component { public Vector4 lightmapScaleOffset { get; set; } }
/// <summary>Stands in for the collider of Unity's built-in physics that CreatePrimitive adds.</summary>
public sealed class BuiltInCollider : Component { }

public sealed partial class GameObject
{
    public T[] GetComponents<T>()
    {
        var found = new System.Collections.Generic.List<T>();
        GetComponents(found);
        return found.ToArray();
    }

    public static GameObject CreatePrimitive(PrimitiveType type)
    {
        var made = new GameObject(type.ToString());
        made.AddComponent<MeshFilter>().sharedMesh = new Mesh { vertices = new[] { new Vector3(-5f, 0f, -5f), new Vector3(-5f, 0f, 5f), new Vector3(5f, 0f, -5f), new Vector3(5f, 0f, 5f) }, triangles = new[] { 0, 1, 2, 2, 1, 3 } };
        made.AddComponent<Renderer>(); made.AddComponent<BuiltInCollider>();
        return made;
    }
}
