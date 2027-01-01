using System;
namespace AxlePhysics.Unity;

/// <summary>Names the physics scene that loading goes to. There is one physics scene, so the scope changes nothing.</summary>
public struct PhysicsSceneLoadScope : IDisposable
{
    public PhysicsSceneLoadScope(PhysicsScene physicsScene) => scene = physicsScene;
    public PhysicsScene scene { get; private set; }
    public readonly void Dispose() { }
}
