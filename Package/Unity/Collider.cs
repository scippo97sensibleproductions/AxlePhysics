using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Base of all colliders. Registers itself with the physics world while enabled.</summary>
[ExecuteAlways]
public abstract class Collider : MonoBehaviour
{
    /// <summary>The collider's shape in world scale.</summary>
    public LowLevelPhysics.GeometryHolder GeometryHolder => LowLevelPhysics.GeometryExtensions.GetGeometryHolder(this);
    public T GetGeometry<T>() where T : struct, LowLevelPhysics.IGeometry => GeometryHolder.As<T>();

    [SerializeField] internal PhysicsMaterial m_Material;
    [SerializeField] internal bool m_IsTrigger;
    [SerializeField] internal float m_ContactOffset = 0.01f;
    [SerializeField] internal bool m_HasModifiableContacts, m_ProvidesContacts;
    [SerializeField] internal LayerMask m_IncludeLayers, m_ExcludeLayers;
    [SerializeField] internal int m_LayerOverridePriority;

    /// <summary>Given by PhysicsRuntime.AssignId on first use and kept until OnDestroy, so ignored pairs survive disabling.</summary>
    [NonSerialized] internal ColliderId Id;
    [NonSerialized] EntityId _entity;
    /// <summary>GetEntityId, asked from Unity once.</summary>
    internal EntityId Entity => _entity == default ? _entity = GetEntityId() : _entity;
    [NonSerialized] GameObject _gameObject;
    /// <summary>gameObject, asked from Unity once: a component never changes its GameObject.</summary>
    internal GameObject Owner => _gameObject is null ? _gameObject = gameObject : _gameObject;
    /// <summary>The body this collider currently belongs to; null while not registered.</summary>
    [NonSerialized] internal BodyHost Host;
    /// <summary>Index in <see cref="BodyHost.Colliders"/>.</summary>
    [NonSerialized] internal int IndexInHost;
    /// <summary>Slot in PoseSync; -1 while not watched.</summary>
    [NonSerialized] internal int PoseSlot = -1;
    /// <summary>Kept by <see cref="ContactListeners"/>: one bit per PhysicsMessage that some script here listens for, and when it asked (0 = never).</summary>
    [NonSerialized] internal byte Hears;
    [NonSerialized] internal int HeardAt;

    [NonSerialized] IntPtr _shape;
    [NonSerialized] Vector3 _cachedOffset, _cachedScale;
    [NonSerialized] Quaternion _cachedRotation;
    [NonSerialized] bool _hasShape, _ownsMaterial;

    static readonly HashSet<Collider> s_shapeHolders = new();

    public bool isTrigger { get => m_IsTrigger; set { if (m_IsTrigger == value) return; m_IsTrigger = value; ApplyFlagsAndMaterial(); } }

    public PhysicsMaterial material
    {
        get
        {
            if (!_ownsMaterial || m_Material == null)
            {
                sharedMaterial = m_Material != null ? Instantiate(m_Material) : ScriptableObject.CreateInstance<PhysicsMaterial>();
                _ownsMaterial = true;
            }
            return m_Material;
        }
        set { sharedMaterial = value; _ownsMaterial = true; }
    }

    public PhysicsMaterial sharedMaterial
    {
        get => m_Material;
        set
        {
            if (m_Material != null && Host != null) m_Material.Changed -= OnMaterialChanged;
            m_Material = value;
            _ownsMaterial = false;
            if (m_Material != null && Host != null) m_Material.Changed += OnMaterialChanged;
            ApplyFlagsAndMaterial();
        }
    }

    void OnMaterialChanged(PhysicsMaterial changed) => ApplyFlagsAndMaterial();

    public Rigidbody attachedRigidbody
    {
        get
        {
            if (Host != null) return Host.Rigidbody;
            Rigidbody body = GetComponentInParent<Rigidbody>(true);
            return body != null ? body : null;
        }
    }

    public Bounds bounds
    {
        get
        {
            PhysicsRuntime.PrepareQuery();
            if (Host == null) return default;
            if (!TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion rotation)) return default;
            Pose pose = ShapePose(transform.position, transform.rotation, offset, rotation);
            (var min, var max) = ShapeTools.Bounds(shape, pose);
            Bounds result = default;
            result.SetMinMax(min.ToUnity(), max.ToUnity());
            return result;
        }
    }

    /// <summary>A bare surface: cannot be moved by forces, and has no closest point.</summary>
    internal virtual bool IsConcave => false;
    /// <summary>Starts building the shape in the background, where that takes long.</summary>
    internal virtual void Prewarm() { }

    public float contactOffset { get => m_ContactOffset; set => m_ContactOffset = value; }
    public bool hasModifiableContacts { get => m_HasModifiableContacts; set { if (m_HasModifiableContacts == value) return; m_HasModifiableContacts = value; ApplyFlagsAndMaterial(); } }
    public bool providesContacts { get => m_ProvidesContacts; set
        {
            m_ProvidesContacts = value;
            if (value && PhysicsRuntime.Exists) PhysicsRuntime.World.Colliders.SetQuiet(Id, false);
        } }

    public LayerMask includeLayers { get => m_IncludeLayers; set { m_IncludeLayers = value; ApplyLayerOverride(); } }
    public LayerMask excludeLayers { get => m_ExcludeLayers; set { m_ExcludeLayers = value; ApplyLayerOverride(); } }
    public int layerOverridePriority { get => m_LayerOverridePriority; set { m_LayerOverridePriority = value; ApplyLayerOverride(); } }

    /// <summary>Hands this collider's own layers and those of its Rigidbody to the engine, when they changed.</summary>
    internal void ApplyLayerOverride()
    {
        if (Id.Value == 0) return;
        Rigidbody body = Host?.Rigidbody;
        int include = m_IncludeLayers, exclude = m_ExcludeLayers;
        if (body is not null) { include |= body.m_IncludeLayers; exclude |= body.m_ExcludeLayers; }
        LayerOverride wanted = (include | exclude) == 0 ? default : new LayerOverride((uint)include, (uint)exclude, m_LayerOverridePriority);
        PhysicsWorld world = PhysicsRuntime.World;
        if (world.Ignored.Overrides.Get(Id) == wanted) return;
        world.Ignored.Overrides.Set(Id, in wanted);
        if (Host == null || !Host.Body.IsValid) return;
        world.UpdateLayer(Host.Body, wakeNeighbours: body is null);
        if (body is not null) world.Bodies.Wake(Host.Body);
        world.Context.RulesChanged(Host.Body);
    }

    public Vector3 ClosestPoint(Vector3 position)
    {
        if (Host == null) return position;
        PhysicsRuntime.PrepareQuery();
        if (IsConcave)
        {
            Debug.LogError($"ClosestPoint is not supported for a concave collider on '{name}'.", this);
            return position;
        }
        if (!TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion rotation)) return position;
        Pose pose = ShapePose(transform.position, transform.rotation, offset, rotation);
        return ShapePairs.ClosestPoint(shape, pose, position.ToCore()).ToUnity();
    }

    public Vector3 ClosestPointOnBounds(Vector3 position) => bounds.Nearest(position);

    public bool Raycast(Ray ray, out RaycastHit hitInfo, float maxDistance)
    {
        hitInfo = default;
        if (Host == null) return false;
        PhysicsRuntime.PrepareQuery();
        if (!TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion rotation)) return false;
        Pose pose = ShapePose(transform.position, transform.rotation, offset, rotation);
        if (!ShapePairs.Raycast(shape, pose, ray.origin.ToCore(), ray.direction.ToCore(), maxDistance, out RayHit coreHit)) return false;
        hitInfo = new RaycastHit { m_Point = coreHit.Point.ToUnity(), m_Normal = coreHit.Normal.ToUnity(), m_Distance = coreHit.Distance, m_Collider = Id.Value, m_Entity = Entity, m_Triangle = -1 };
        return true;
    }

    protected virtual void OnEnable()
    {
        if (PreviewScenes.Contains(gameObject)) return;
        if (m_Material != null) m_Material.Changed += OnMaterialChanged;
        PhysicsRuntime.Register(this);
        ApplyFlagsAndMaterial(); // the material or layer may have changed while this was disabled
    }

    protected virtual void OnDisable()
    {
        PhysicsRuntime.Unregister(this);
        if (m_Material != null) m_Material.Changed -= OnMaterialChanged;
    }

    protected virtual void OnDestroy()
    {
        PhysicsRuntime.Forget(this);
        if (m_Material != null) m_Material.Changed -= OnMaterialChanged;
        ReleaseCachedShape();
        s_shapeHolders.Remove(this);
    }

    protected virtual void OnTransformParentChanged()
    {
        if (Host != null) PhysicsRuntime.Rehome(this);
    }

    protected virtual void OnValidate()
    {
        if (Host == null) return;
        ShapeChanged();
        ApplyFlagsAndMaterial();
    }

    /// <summary>
    /// Creates this collider's shape for the given world scale. The offset is in the collider's own unscaled, rotated space
    /// (already multiplied by the scale). The caller owns one reference to the shape. Returns false when there is nothing to build.
    /// </summary>
    internal abstract bool TryBuildShape(Vector3 scale, out IntPtr shape, out Vector3 offset, out Quaternion rotation);
    /// <summary>
    /// TryBuildShape for the current lossyScale, cached until ShapeChanged or another scale. Works on inactive colliders too.
    /// The collider keeps the reference; callers must not release it.
    /// </summary>
    /// <summary>
    /// Within 0.02 %. The world scale of an animated bone wobbles by rounding; without this tolerance its hull would be cooked again every step.
    /// Always compared with the scale the shape was built for, so small changes cannot add up.
    /// </summary>
    static bool SameScale(Vector3 built, Vector3 now)
    {
        const float Relative = 2e-4f;
        return MathF.Abs(now.x - built.x) <= Relative * MathF.Abs(built.x) && MathF.Abs(now.y - built.y) <= Relative * MathF.Abs(built.y) && MathF.Abs(now.z - built.z) <= Relative * MathF.Abs(built.z);
    }

    internal bool TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion rotation)
    {
        shape = IntPtr.Zero; offset = Vector3.zero; rotation = Quaternion.identity;
        Vector3 scale = transform.lossyScale;
        if (_hasShape && _shape != IntPtr.Zero && SameScale(_cachedScale, scale))
        {
            shape = _shape; offset = _cachedOffset; rotation = _cachedRotation;
            return true;
        }
        ReleaseCachedShape();
        s_shapeHolders.Remove(this);
        _ = PhysicsRuntime.World;
        if (!TryBuildShape(scale, out shape, out offset, out rotation)) return false;
        _shape = shape; _cachedOffset = offset; _cachedRotation = rotation; _cachedScale = scale; _hasShape = true;
        s_shapeHolders.Add(this);
        return true;
    }
    /// <summary>World pose of a shape on a Transform at the given pose; the offset already contains the scale.</summary>
    internal static Pose ShapePose(Vector3 position, Quaternion rotation, Vector3 offset, Quaternion shapeRotation)
        => new Pose((position + rotation * offset).ToCore(), (rotation * shapeRotation).ToCore());
    /// <summary>Hands layer, trigger flag and material to the engine; nothing without an id.</summary>
    internal void ApplyFlagsAndMaterial()
    {
        if (Id.Value == 0) return;
        SurfaceMaterial core = m_Material != null ? m_Material.ToCore() : SurfaceMaterial.Default;
        PhysicsRuntime.World.Colliders.SetFlags(Id, gameObject.layer, m_IsTrigger);
        PhysicsRuntime.World.Colliders.SetModifiable(Id, m_HasModifiableContacts);
        PhysicsRuntime.World.Colliders.SetMaterial(Id, core);
        ApplyLayerOverride();
        if (Host != null) PhysicsRuntime.MarkDirty(Host);
    }
    /// <summary>Drops every cached shape of every collider, before Jolt shuts down.</summary>
    internal static void ReleaseAllShapes()
    {
        CharacterController.ReleaseMovers();
        foreach (Collider collider in s_shapeHolders) collider.ReleaseCachedShape();
        s_shapeHolders.Clear();
    }
    /// <summary>Tells the world that size, centre or mesh changed.</summary>
    internal void ShapeChanged()
    {
        ReleaseCachedShape();
        s_shapeHolders.Remove(this);
        if (Host != null) PhysicsRuntime.MarkDirty(Host);
    }

    void ReleaseCachedShape()
    {
        if (!_hasShape) return;
        ShapeTools.Release(_shape);
        _shape = IntPtr.Zero;
        _hasShape = false;
    }
}
