using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Objects in Prefab Mode and Inspector previews must stay out of the physics world.</summary>
internal static class PreviewScenes
{
#if UNITY_EDITOR
    public static bool Contains(GameObject go) => UnityEditor.SceneManagement.EditorSceneManager.IsPreviewSceneObject(go);
#else
    public static bool Contains(GameObject go) => false;
#endif
}
