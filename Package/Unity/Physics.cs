using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Unity's Physics class on Jolt. Settings here; casts, overlaps and shape pairs in the other parts.</summary>
public static partial class Physics
{
    public const int IgnoreRaycastLayer = 1 << 2, DefaultRaycastLayers = ~IgnoreRaycastLayer, AllLayers = ~0;

    static Vector3 s_gravity = new(0f, -9.81f, 0f);
    static float s_bounceThreshold = 2f;
    static readonly uint[] s_layerMasks = CreateAllLayerMasks();

    public static Vector3 gravity
    {
        get => s_gravity;
        set { s_gravity = value; if (PhysicsRuntime.Exists) PhysicsRuntime.World.Context.SetGravity(value.ToCore()); }
    }

    public static PhysicsScene defaultPhysicsScene => new(true);
    public static SimulationMode simulationMode { get; set; } = SimulationMode.FixedUpdate;
    public static bool invokeCollisionCallbacks { get; set; } = true;
    public static bool generateOnTriggerStayEvents { get; set; } = true;
    public static bool reuseCollisionCallbacks { get; set; } = true;
    public static bool queriesHitTriggers { get; set; } = true;
    public static bool queriesHitBackfaces { get; set; }

    public delegate void ContactEventDelegate(PhysicsScene scene, global::Unity.Collections.NativeArray<ContactPairHeader>.ReadOnly headerArray);
    public static event ContactEventDelegate ContactEvent;
    internal static ContactEventDelegate ContactEventHandlers => ContactEvent;

    public static event Action<PhysicsScene, global::Unity.Collections.NativeArray<ModifiableContactPair>> ContactModifyEvent
    {
        add => ContactModification.Add(value);
        remove => ContactModification.Remove(value);
    }

    public static event Action<PhysicsScene, global::Unity.Collections.NativeArray<ModifiableContactPair>> ContactModifyEventCCD
    {
        // Jolt does not tell fast-body contacts apart; they arrive in ContactModifyEvent.
        add { }
        remove { }
    }

    // Settings without effect in Jolt: stored so game code reads back what it wrote.
    public static float defaultContactOffset { get; set; } = 0.01f;
    public static float sleepThreshold { get; set; } = 0.005f;
    public static float defaultMaxDepenetrationVelocity { get; set; } = 10f;
    /// <summary>Stored only: a choice between two ways PhysX spreads friction over a contact.</summary>
    public static bool improvedPatchFriction { get; set; }
    public static float defaultMaxAngularSpeed { get; set; } = 50f;
    public static int defaultSolverIterations { get; set; } = 6;
    public static int defaultSolverVelocityIterations { get; set; } = 1;

    public static float bounceThreshold
    {
        get => s_bounceThreshold;
        set { s_bounceThreshold = value; if (PhysicsRuntime.Exists) PhysicsRuntime.World.Colliders.BounceThreshold = value; }
    }

    /// <summary>Applies gravity, bounce threshold and layer rules to a new world.</summary>
    internal static void ApplySettings(PhysicsWorld world)
    {
        world.Context.SetGravity(s_gravity.ToCore());
        world.Colliders.BounceThreshold = s_bounceThreshold;
        for (int a = 0; a < 32; a++)
            for (int b = a; b < 32; b++)
                world.Context.Layers.SetCollides(a, b, (s_layerMasks[a] & (1u << b)) != 0);
    }

    public static void IgnoreLayerCollision(int layer1, int layer2, bool ignore = true)
    {
        if ((uint)layer1 >= 32u) throw new ArgumentOutOfRangeException(nameof(layer1));
        if ((uint)layer2 >= 32u) throw new ArgumentOutOfRangeException(nameof(layer2));
        bool collides = !ignore;
        if (collides == !GetIgnoreLayerCollision(layer1, layer2)) return;
        if (collides) s_layerMasks[layer1] |= 1u << layer2; else s_layerMasks[layer1] &= ~(1u << layer2);
        if (layer1 != layer2)
        {
            if (collides) s_layerMasks[layer2] |= 1u << layer1; else s_layerMasks[layer2] &= ~(1u << layer1);
        }
        if (!PhysicsRuntime.Exists) return;
        PhysicsRuntime.World.Context.Layers.SetCollides(layer1, layer2, collides);
        PhysicsRuntime.AllRulesChanged();
    }

    public static bool GetIgnoreLayerCollision(int layer1, int layer2)
    {
        if ((uint)layer1 >= 32u) throw new ArgumentOutOfRangeException(nameof(layer1));
        if ((uint)layer2 >= 32u) throw new ArgumentOutOfRangeException(nameof(layer2));
        return (s_layerMasks[layer1] & (1u << layer2)) == 0;
    }

    public static void IgnoreCollision(Collider collider1, Collider collider2, bool ignore = true)
    {
        ArgumentNullException.ThrowIfNull(collider1, nameof(collider1));
        ArgumentNullException.ThrowIfNull(collider2, nameof(collider2));
        if (ReferenceEquals(collider1, collider2)) return;

        PhysicsRuntime.PrepareQuery();
        PhysicsRuntime.AssignId(collider1);
        PhysicsRuntime.AssignId(collider2);

        // AssignId is static to the runtime; if it left an id unassigned there is nothing to store yet.
        // Keep the pair lookup total so reads return false instead of consulting a missing id.
        PhysicsWorld world = PhysicsRuntime.World;
        world.Ignored.Set(collider1.Id, collider2.Id, ignore);

        WakeBodyOf(collider1);
        WakeBodyOf(collider2);
        // One body of the pair is enough, but either may not exist yet.
        if (collider1.Host != null) world.Context.RulesChanged(collider1.Host.Body);
        if (collider2.Host != null) world.Context.RulesChanged(collider2.Host.Body);
    }

    public static bool GetIgnoreCollision(Collider collider1, Collider collider2)
    {
        ArgumentNullException.ThrowIfNull(collider1, nameof(collider1));
        ArgumentNullException.ThrowIfNull(collider2, nameof(collider2));
        if (ReferenceEquals(collider1, collider2)) return false;
        if (collider1.Id.Value == 0 || collider2.Id.Value == 0) return false;
        return PhysicsRuntime.World.Ignored.IsIgnored(collider1.Id, collider2.Id);
    }

    public static void Simulate(float step)
    {
        if (simulationMode != SimulationMode.Script)
        {
            Debug.LogError($"Physics.Simulate can only be called when simulationMode is Script (current: {simulationMode}).");
            return;
        }
        if (step <= 0f) return;
        PhysicsRuntime.Step(step);
    }

    public static void SyncTransforms() => PhysicsRuntime.SyncTransforms();

    /// <summary>Cooking happens by itself in the background, so there is nothing to do here.</summary>
    public static void BakeMesh(EntityId meshEntityId, bool convex) { }

    /// <summary>Cooking happens by itself in the background, so there is nothing to do here.</summary>
    public static void BakeMesh(EntityId meshEntityId, bool convex, MeshColliderCookingOptions cookingOptions) { }

    /// <summary>The broadphase is fine as it is, so there is nothing to do here.</summary>
    public static void RebuildBroadphaseRegions(Bounds worldBounds, int subdivisions = 1) { }

    internal static QueryFilter Filter(int layerMask, QueryTriggerInteraction triggers) => new()
    {
        Layers = unchecked((uint)layerMask),
        HitSensors = triggers switch
        {
            QueryTriggerInteraction.Ignore => false,
            QueryTriggerInteraction.Collide => true,
            _ => queriesHitTriggers,
        },
        HitBackFaces = queriesHitBackfaces,
    };

    static uint[] CreateAllLayerMasks()
    {
        var masks = new uint[32];
        for (int i = 0; i < masks.Length; i++) masks[i] = 0xFFFFFFFFu;
        return masks;
    }

    static void WakeBodyOf(Collider collider)
    {
        BodyHost host = collider.Host;
        if (host == null || !host.Body.IsValid || host.Rigidbody == null) return;
        if (!PhysicsRuntime.Exists) return;
        PhysicsRuntime.World.Bodies.Wake(host.Body);
    }
}
