using UnityEngine;
using UnityEngine.SceneManagement;
namespace AxlePhysics.Unity;

[System.Flags]
public enum SimulationStage : ushort { None = 0, PrepareSimulation = 1, RunSimulation = 2, PublishSimulationResults = 4, All = 7 }

[System.Flags]
public enum SimulationOption : ushort { None = 0, SyncTransforms = 1, IgnoreEmptyScenes = 2, All = 3 }

/// <summary>Unity's per-scene query object. There is one physics world, so every scene returns the same one.</summary>
public readonly struct PhysicsScene : System.IEquatable<PhysicsScene>
{
    readonly bool _valid;
    internal PhysicsScene(bool valid) => _valid = valid;

    public bool IsValid() => _valid;
    public bool IsEmpty() => PhysicsRuntime.IsEmpty;
    public void Simulate(float step) => Physics.Simulate(step);

    /// <summary>Runs parts of a step: prepare takes over Transforms, run advances the world, publish writes poses and sends messages.</summary>
    public void RunSimulationStages(float step, SimulationStage stages, SimulationOption options = SimulationOption.All)
    {
        if (Physics.simulationMode != SimulationMode.Script)
        {
            Debug.LogError($"RunSimulationStages can only be called when simulationMode is Script (current: {Physics.simulationMode}).");
            return;
        }
        PhysicsRuntime.ThrowIfDispatching();
        if ((stages & SimulationStage.PrepareSimulation) != 0 && (options & SimulationOption.SyncTransforms) != 0)
            PhysicsRuntime.SyncTransforms();
        bool skip = (options & SimulationOption.IgnoreEmptyScenes) != 0 && IsEmpty();
        if ((stages & SimulationStage.RunSimulation) != 0 && step > 0f && !skip) PhysicsRuntime.Run(step);
        if ((stages & SimulationStage.PublishSimulationResults) != 0) PhysicsRuntime.Publish();
    }

    /// <summary>For scenes of one's own in Unity. The default scene, the only one here, does it by itself, and refuses it as Unity does.</summary>
    public void InterpolateBodies() => Debug.LogError("InterpolateBodies cannot be called on the default physics scene; it interpolates by itself.");
    /// <inheritdoc cref="InterpolateBodies"/>
    public void ResetInterpolationPoses() => Debug.LogError("ResetInterpolationPoses cannot be called on the default physics scene; it resets them by itself.");
    /// <summary>The buffers are small and used again by the next step, so they stay.</summary>
    public void ReleaseLastSimulationStepBuffers() { }

    public bool Raycast(Vector3 origin, Vector3 direction, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.Raycast(origin, direction, maxDistance, layerMask, queryTriggerInteraction);
    public bool Raycast(Vector3 origin, Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.Raycast(origin, direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);
    public int Raycast(Vector3 origin, Vector3 direction, RaycastHit[] raycastHits, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.RaycastNonAlloc(origin, direction, raycastHits, maxDistance, layerMask, queryTriggerInteraction);

    public bool SphereCast(Vector3 origin, float radius, Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.SphereCast(origin, radius, direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);
    public int SphereCast(Vector3 origin, float radius, Vector3 direction, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.SphereCastNonAlloc(origin, radius, direction, results, maxDistance, layerMask, queryTriggerInteraction);

    public bool CapsuleCast(Vector3 point1, Vector3 point2, float radius, Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.CapsuleCast(point1, point2, radius, direction, out hitInfo, maxDistance, layerMask, queryTriggerInteraction);
    public int CapsuleCast(Vector3 point1, Vector3 point2, float radius, Vector3 direction, RaycastHit[] results, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.CapsuleCastNonAlloc(point1, point2, radius, direction, results, maxDistance, layerMask, queryTriggerInteraction);

    public bool BoxCast(Vector3 center, Vector3 halfExtents, Vector3 direction, out RaycastHit hitInfo, Quaternion orientation = default, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.BoxCast(center, halfExtents, direction, out hitInfo, orientation, maxDistance, layerMask, queryTriggerInteraction);
    public int BoxCast(Vector3 center, Vector3 halfExtents, Vector3 direction, RaycastHit[] results, Quaternion orientation = default, float maxDistance = Mathf.Infinity, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.BoxCastNonAlloc(center, halfExtents, direction, results, orientation, maxDistance, layerMask, queryTriggerInteraction);

    public int OverlapSphere(Vector3 position, float radius, Collider[] results, int layerMask = Physics.AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.OverlapSphereNonAlloc(position, radius, results, layerMask, queryTriggerInteraction);
    public int OverlapCapsule(Vector3 point0, Vector3 point1, float radius, Collider[] results, int layerMask = Physics.AllLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.OverlapCapsuleNonAlloc(point0, point1, radius, results, layerMask, queryTriggerInteraction);
    public int OverlapBox(Vector3 center, Vector3 halfExtents, Collider[] results, Quaternion orientation = default, int layerMask = Physics.DefaultRaycastLayers, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal) =>
        Physics.OverlapBoxNonAlloc(center, halfExtents, results, orientation, layerMask, queryTriggerInteraction);

    public bool Equals(PhysicsScene other) => _valid == other._valid;
    public override bool Equals(object other) => other is PhysicsScene scene && Equals(scene);
    public override int GetHashCode() => _valid ? 1 : 0;
    public static bool operator ==(PhysicsScene a, PhysicsScene b) => a.Equals(b);
    public static bool operator !=(PhysicsScene a, PhysicsScene b) => !a.Equals(b);
}

public static class PhysicsSceneExtensions
{
    public static PhysicsScene GetPhysicsScene(this Scene scene) => Physics.defaultPhysicsScene;
}
