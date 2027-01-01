using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>GameObject creation for terrains, with our collider instead of Unity's built-in physics one.</summary>
public static class PhysicsTerrain
{
    public static GameObject Create(TerrainData data)
    {
        GameObject made = Terrain.CreateTerrainGameObject(data);
        made.SetActive(false); // our collider registers once, with its data, when the object is switched on again
        foreach (Component part in made.GetComponents<Component>())
        {
            // Everything besides these is Unity's collider; its type is not named, so this layer needs no reference to Unity's physics.
            if (part is not (Transform or Terrain)) Object.DestroyImmediate(part);
        }
        TerrainCollider collider = made.AddComponent<TerrainCollider>();
        collider.terrainData = data;
        made.SetActive(true);
        return made;
    }
}
