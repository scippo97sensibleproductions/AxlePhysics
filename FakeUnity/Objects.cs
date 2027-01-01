using System;
using System.Collections;
using System.Collections.Generic;
using System.Numerics;
using System.Reflection;
using System.Runtime.CompilerServices;

namespace UnityEngine;

/// <summary>Stand-in for UnityEngine.Resources.</summary>
public static class Resources
{
    public static Object EntityIdToObject(EntityId entityId) => Object.FindById(entityId);
}

/// <summary>Stand-in for UnityEngine.Object: destroyed objects compare equal to null.</summary>
public class Object
{
    string _name;
    ulong _id;
    internal bool Destroyed;
    static ulong s_nextId = 1;
    static readonly List<Object> s_pendingDestroy = new();

    internal Object()
    {
        _id = s_nextId++;
    }

    public string name { get => _name; set => _name = value; }

    // An id is only known to others through this call, so objects are entered here; weak, so tests do not keep them alive.
    static readonly Dictionary<ulong, WeakReference<Object>> s_byId = new();
    public EntityId GetEntityId()
    {
        if (!s_byId.ContainsKey(_id)) s_byId[_id] = new WeakReference<Object>(this);
        return EntityId.FromULong(_id);
    }

    internal static Object FindById(EntityId id) => s_byId.TryGetValue(EntityId.ToULong(id), out var entry) && entry.TryGetTarget(out Object found) && Alive(found) ? found : null;

    public static bool operator ==(Object lhs, Object rhs) => IsNull(lhs) == IsNull(rhs) && (IsNull(lhs) || ReferenceEquals(lhs, rhs));
    public static bool operator !=(Object lhs, Object rhs) => !(lhs == rhs);
    public static implicit operator bool(Object o) => !IsNull(o);
    internal static bool IsNull(Object o) => o is null || o.Destroyed;
    /// <summary>True when <paramref name="o"/> is destroyed (Unity's null rule, for the transform jobs in Engine.cs).</summary>
    public static bool IsDestroyed(Object o) => IsNull(o);

    static bool Alive(Object o) => o is not null && !o.Destroyed;

    internal static void EnsureAlive(Object o)
    {
        if (!Alive(o)) throw new InvalidOperationException("Object is destroyed or null.");
    }

    public override bool Equals(object obj) => ReferenceEquals(this, obj);
    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);
    public override string ToString() => IsNull(this) ? "(null)" : (name ?? GetType().Name);

    /// <summary>Queues destruction at FakeEngine's end of frame: call <see cref="FlushDestroyed"/> then.</summary>
    public static void Destroy(Object obj)
    {
        if (obj is null || obj.Destroyed) return;
        if (!s_pendingDestroy.Contains(obj)) s_pendingDestroy.Add(obj);
    }

    public static void DestroyImmediate(Object obj) => DestroyObject(obj);

    internal static void FlushDestroyed()
    {
        if (s_pendingDestroy.Count == 0) return;
        Object[] pending = s_pendingDestroy.ToArray();
        s_pendingDestroy.Clear();
        foreach (Object o in pending) DestroyObject(o);
    }

    static void DestroyObject(Object obj)
    {
        if (obj is null || obj.Destroyed) return;
        if (obj is GameObject go)
        {
            go.DestroyTree();
            return;
        }
        if (obj is Component comp)
        {
            comp.DestroySelf();
            return;
        }
        // ScriptableObject and plain Object: no messages, just the null state.
        obj.Destroyed = true;
    }

    /// <summary>Clones a ScriptableObject's fields with a new identity; event fields are cleared.</summary>
    public static T Instantiate<T>(T original) where T : Object
    {
        if (!Alive(original)) throw new ArgumentNullException(nameof(original));
        if (original is not ScriptableObject) throw new NotSupportedException("FakeUnity Instantiate supports ScriptableObjects only.");
        var clone = (T)MemberwiseShallowClone(original);
        clone._id = s_nextId++;
        clone.Destroyed = false;
        clone.ClearEvents();
        if (clone is ScriptableObject so) so.SendOnEnable();
        return clone;
    }

    static object MemberwiseShallowClone(object source)
    {
        MethodInfo m = typeof(object).GetMethod("MemberwiseClone", BindingFlags.Instance | BindingFlags.NonPublic);
        return m.Invoke(source, null);
    }

    internal virtual void ClearEvents() { }

    internal static void ClearEventFields(object target)
    {
        for (Type t = target.GetType(); t is not null && t != typeof(Object); t = t.BaseType)
        {
            foreach (FieldInfo f in t.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly))
            {
                if (f.FieldType.IsSubclassOf(typeof(Delegate)) || f.FieldType == typeof(Delegate))
                    f.SetValue(target, null);
            }
        }
    }
}

/// <summary>Stand-in for UnityEngine.ScriptableObject.</summary>
public class ScriptableObject : Object
{
    /// <summary>Creates an instance and calls its OnEnable (any access level).</summary>
    public static T CreateInstance<T>() where T : ScriptableObject
    {
        var obj = (T)Activator.CreateInstance(typeof(T), true);
        obj.SendOnEnable();
        return obj;
    }

    internal override void ClearEvents() => ClearEventFields(this);

    internal void SendOnEnable() => Messages.Send(this, "OnEnable");
}

/// <summary>Stand-in for UnityEngine.Component.</summary>
public class Component : Object
{
    internal GameObject _gameObject;
    internal bool _awakeDone;
    internal bool _enabledState = true;

    /// <summary>The GameObject this component is on.</summary>
    public GameObject gameObject => _gameObject;
    /// <summary>The Transform of this component's GameObject.</summary>
    public Transform transform => _gameObject is null ? null : _gameObject._transform;

    /// <summary>First component of type <typeparamref name="T"/> on this GameObject, or null.</summary>
    public T GetComponent<T>() => _gameObject is null ? default : _gameObject.GetComponent<T>();

    /// <summary>First component of type <typeparamref name="T"/> at or above this component, optionally including inactive objects.</summary>
    public T GetComponentInParent<T>(bool includeInactive = false) =>
        _gameObject is null ? default : _gameObject.GetComponentInParent<T>(includeInactive);

    /// <summary>All components of type <typeparamref name="T"/> at or below this component's GameObject.</summary>
    public void GetComponentsInChildren<T>(bool includeInactive, List<T> result) =>
        _gameObject?.GetComponentsInChildren(includeInactive, result);

    /// <summary>All components of type <typeparamref name="T"/> at or below this component's GameObject.</summary>
    public T[] GetComponentsInChildren<T>(bool includeInactive = false) =>
        _gameObject is null ? Array.Empty<T>() : _gameObject.GetComponentsInChildren<T>(includeInactive);

    /// <summary>Appends this GameObject's components of type <typeparamref name="T"/> to <paramref name="result"/>.</summary>
    public void GetComponents<T>(List<T> result) => _gameObject?.GetComponents(result);

    internal bool ActiveNow => _gameObject is not null && !Destroyed && _gameObject.ActiveInHierarchyNow;
    internal bool BehaviourEnabled => _enabledState;

    internal void EnsureAwake()
    {
        if (_awakeDone || Destroyed) return;
        _awakeDone = true;
        Messages.Send(this, "Awake");
    }

    internal void SendEnable()
    {
        if (Destroyed || !ActiveNow) return;
        EnsureAwake();
        if (this is Behaviour) Messages.Send(this, "OnEnable");
    }

    internal void SendDisable()
    {
        if (Destroyed) return;
        if (this is Behaviour) Messages.Send(this, "OnDisable");
    }

    internal void SendDestroy()
    {
        if (ActiveNow && this is Behaviour b && b._enabledState) Messages.Send(this, "OnDisable");
        if (_awakeDone) Messages.Send(this, "OnDestroy");
    }


    internal void DestroySelf()
    {
        if (_gameObject is null)
        {
            Destroyed = true;
            return;
        }
        bool wasActive = _gameObject.ActiveInHierarchyNow;
        if (wasActive && _enabledState && this is Behaviour) Messages.Send(this, "OnDisable");
        if (_awakeDone) Messages.Send(this, "OnDestroy");
        _gameObject.RemoveComponent(this);
        Destroyed = true;
    }
}

/// <summary>Stand-in for UnityEngine.Behaviour.</summary>
public class Behaviour : Component
{
    /// <summary>Enabled state; changing it on an active object sends OnEnable/OnDisable.</summary>
    public bool enabled
    {
        get => _enabledState;
        set
        {
            if (_enabledState == value) return;
            _enabledState = value;
            if (_gameObject is null || Destroyed) return;
            if (!_gameObject.ActiveInHierarchyNow) return;
            if (value) SendEnable();
            else SendDisable();
        }
    }

    /// <summary>True while enabled and its GameObject is active in the hierarchy.</summary>
    public bool isActiveAndEnabled => _enabledState && ActiveNow;
}

/// <summary>Handle returned by <see cref="MonoBehaviour.StartCoroutine"/>.</summary>
public class Coroutine
{
    internal Coroutine(IEnumerator routine) => Routine = routine;
    internal IEnumerator Routine { get; }
    internal bool Done;
}

/// <summary>Stand-in for UnityEngine.MonoBehaviour; coroutines advance once per engine frame.</summary>
public class MonoBehaviour : Behaviour
{
    internal static readonly List<Coroutine> s_coroutines = new();

    /// <summary>Advances <paramref name="routine"/> once now, then once per <see cref="StepCoroutines"/>.</summary>
    public Coroutine StartCoroutine(IEnumerator routine)
    {
        if (routine is null) return null;
        var handle = new Coroutine(routine);
        bool more = routine.MoveNext();
        if (!more) { handle.Done = true; return handle; }
        s_coroutines.Add(handle);
        return handle;
    }

    internal static void StepCoroutines()
    {
        for (int i = s_coroutines.Count - 1; i >= 0; i--)
        {
            Coroutine c = s_coroutines[i];
            if (c.Done || !c.Routine.MoveNext()) { c.Done = true; s_coroutines.RemoveAt(i); }
        }
    }
}

/// <summary>Stand-in for UnityEngine.GameObject.</summary>
public sealed partial class GameObject : Object
{
    internal readonly List<Component> _components = new();
    internal Transform _transform;
    internal bool _activeSelf = true;
    internal GameObject _parentGo;
    internal readonly List<GameObject> _children = new();

    static readonly List<GameObject> s_all = new();

    /// <summary>Every GameObject ever created and not yet destroyed (test clean-up).</summary>
    internal static IReadOnlyList<GameObject> AllObjects => s_all;

    /// <summary>Calls a parameterless method (FixedUpdate, Update, ...) on every active, enabled behaviour.</summary>
    internal static void Broadcast(string message)
    {
        var gos = s_all.ToArray();
        foreach (GameObject go in gos)
        {
            if (go.Destroyed || !go.ActiveInHierarchyNow) continue;
            Component[] comps = go._components.ToArray();
            foreach (Component c in comps)
            {
                if (c.Destroyed || c is not Behaviour b || !b.isActiveAndEnabled) continue;
                Messages.Send(c, message);
            }
        }
    }

    /// <summary>Destroys every GameObject and clears pending coroutines (test clean-up).</summary>
    internal static void DestroyAll()
    {
        GameObject[] gos = s_all.ToArray();
        foreach (GameObject go in gos) go.DestroyTree();
        s_all.Clear();
        MonoBehaviour.s_coroutines.Clear();
    }

    /// <summary>Creates an active GameObject with a Transform.</summary>
    public GameObject() : this(null) { }

    /// <summary>Creates an active GameObject with the given name and a Transform.</summary>
    public GameObject(string name)
    {
        this.name = name;
        _activeSelf = true;
        _transform = new Transform { _gameObject = this };
        _components.Add(_transform);
        _transform._awakeDone = true;
        s_all.Add(this);
    }

    /// <summary>Creates a GameObject, then adds each component type in order; nested private types work.</summary>
    public GameObject(string name, params Type[] components)
    {
        this.name = name;
        _activeSelf = true;
        _transform = new Transform { _gameObject = this };
        _components.Add(_transform);
        _transform._awakeDone = true;
        s_all.Add(this);
        if (components is not null)
            foreach (Type t in components) AddComponent(t);
    }

    public Transform transform => _transform;
    /// <summary>This GameObject itself (Components expose it too).</summary>
    public GameObject gameObject => this;
    public int layer { get; set; }
    public bool activeSelf => _activeSelf;
    public bool activeInHierarchy => ActiveInHierarchyNow;
    internal bool ActiveInHierarchyNow => !_activeSelf ? false : _parentGo is null || _parentGo.ActiveInHierarchyNow;

    /// <summary>Deactivating sends OnDisable down the subtree; activating sends Awake (once) then OnEnable.</summary>
    public void SetActive(bool value)
    {
        if (_activeSelf == value) return;
        bool was = ActiveInHierarchyNow;
        _activeSelf = value;
        bool now = ActiveInHierarchyNow;
        if (was == now) return;
        if (now) ActivateSubtree();
        else DeactivateSubtree();
    }

    void ActivateSubtree()
    {
        foreach (Component c in _components.ToArray())
        {
            if (c.Destroyed) continue;
            c.EnsureAwake();
            if (c is Behaviour b && b._enabledState) Messages.Send(c, "OnEnable");
        }
        foreach (GameObject child in _children.ToArray())
            if (!child.Destroyed && child._activeSelf) child.ActivateSubtree();
    }

    void DeactivateSubtree()
    {
        foreach (Component c in _components.ToArray())
        {
            if (c.Destroyed) continue;
            if (c is Behaviour b && b._enabledState) Messages.Send(c, "OnDisable");
        }
        foreach (GameObject child in _children.ToArray())
            if (!child.Destroyed && child._activeSelf) child.DeactivateSubtree();
    }

    /// <summary>Adds a component; on an active object Awake runs now (then OnEnable if enabled).</summary>
    public T AddComponent<T>() where T : Component => (T)AddComponent(typeof(T));

    /// <summary>Adds a component of the given type; non-public and private nested types are created too.</summary>
    public Component AddComponent(Type componentType)
    {
        if (componentType is null) throw new ArgumentNullException(nameof(componentType));
        if (!typeof(Component).IsAssignableFrom(componentType))
            throw new ArgumentException(componentType.FullName + " is not a Component.");
        EnsureAlive(this);
        var comp = (Component)Activator.CreateInstance(componentType, true);
        comp._gameObject = this;
        comp._enabledState = true;
        if (comp is Transform) _transform = (Transform)comp;
        _components.Add(comp);
        if (ActiveInHierarchyNow)
        {
            comp.EnsureAwake();
            if (comp is Behaviour b && b._enabledState) Messages.Send(comp, "OnEnable");
        }
        return comp;
    }

    internal void RemoveComponent(Component comp) => _components.Remove(comp);

    /// <summary>First component of type <typeparamref name="T"/> on this GameObject, or null.</summary>
    public T GetComponent<T>()
    {
        foreach (Component c in _components)
            if (c is T t && !c.Destroyed) return t;
        return default;
    }

    /// <summary>First component of type <typeparamref name="T"/>, starting at <paramref name="startAt"/> and walking up parents.</summary>
    public T GetComponentInParent<T>(bool includeInactive = false)
    {
        for (GameObject go = this; go is not null; go = go._parentGo)
        {
            bool active = go.ActiveInHierarchyNow;
            if (!includeInactive && !active) continue;
            T found = go.GetComponent<T>();
            if (found is not null) return found;
        }
        return default;
    }

    /// <summary>Appends every component of type <typeparamref name="T"/> on this GameObject to <paramref name="result"/>.</summary>
    public void GetComponents<T>(List<T> result)
    {
        if (result is null) throw new ArgumentNullException(nameof(result));
        foreach (Component c in _components)
            if (c is T t && !c.Destroyed) result.Add(t);
    }

    /// <summary>Appends matches on this GameObject and all descendants; inactive subtrees need <paramref name="includeInactive"/>.</summary>
    public void GetComponentsInChildren<T>(bool includeInactive, List<T> result)
    {
        if (result is null) throw new ArgumentNullException(nameof(result));
        CollectInChildren<T>(includeInactive, result);
    }

    /// <summary>Array version of <see cref="GetComponentsInChildren{T}(bool,List{T})"/>.</summary>
    public T[] GetComponentsInChildren<T>(bool includeInactive = false)
    {
        var list = new List<T>();
        GetComponentsInChildren(includeInactive, list);
        return list.ToArray();
    }

    void CollectInChildren<T>(bool includeInactive, List<T> result)
    {
        bool activeHere = includeInactive || ActiveInHierarchyNow;
        if (activeHere)
        {
            foreach (Component c in _components)
                if (c is T t && !c.Destroyed) result.Add(t);
        }
        foreach (GameObject child in _children)
        {
            if (child.Destroyed) continue;
            if (!includeInactive && !child._activeSelf) continue;
            child.CollectInChildren(includeInactive, result);
        }
    }

    internal void DestroyTree()
    {
        if (Destroyed) return;
        bool wasActive = ActiveInHierarchyNow;
        Component[] comps = _components.ToArray();
        foreach (Component c in comps)
        {
            if (c.Destroyed) continue;
            if (wasActive && c is Behaviour b && b._enabledState) Messages.Send(c, "OnDisable");
            if (c._awakeDone) Messages.Send(c, "OnDestroy");
            c.Destroyed = true;
        }
        _components.Clear();
        GameObject[] children = _children.ToArray();
        _children.Clear();
        foreach (GameObject child in children) { child._parentGo = null; child.DestroyTree(); }
        if (_parentGo is not null) _parentGo._children.Remove(this);
        _parentGo = null;
        Transform t = _transform;
        if (t is not null) t.Destroyed = true;
        Destroyed = true;
        s_all.Remove(this);
    }
}

/// <summary>
/// Stand-in for UnityEngine.Transform. Local TRS; world pose through the parent chain (scale included).
/// </summary>
public class Transform : Component
{
    internal Vector3 _localPosition;
    internal Quaternion _localRotation = Quaternion.identity;
    internal Vector3 _localScale = Vector3.one;
    internal Transform _parent;

    /// <summary>Parent transform or null. Setting it keeps the world pose.</summary>
    public Transform parent
    {
        get => _parent;
        set => SetParent(value, true);
    }

    /// <summary>Changes the parent; with <paramref name="worldPositionStays"/> the world pose is kept.</summary>
    public void SetParent(Transform parent, bool worldPositionStays = true)
    {
        if (ReferenceEquals(parent, _parent)) return;
        if (parent is not null && IsAncestorOf(parent, this))
            throw new InvalidOperationException("A Transform cannot be parented to itself or a descendant.");

        Vector3 worldPos = default;
        Quaternion worldRot = default;
        Vector3 lossy = default;
        if (worldPositionStays)
        {
            GetWorldPose(out worldPos, out worldRot);
            lossy = lossyScale;
        }

        GameObject newParentGo = parent?._gameObject;
        if (_parent is not null && _parent._gameObject is not null)
            _parent._gameObject._children.Remove(_gameObject);
        _parent = parent;
        if (_gameObject is not null)
        {
            _gameObject._parentGo = newParentGo;
            if (newParentGo is not null) newParentGo._children.Add(_gameObject);
        }

        if (worldPositionStays)
        {
            if (_parent is null)
            {
                _localPosition = worldPos;
                _localRotation = worldRot;
                _localScale = lossy;
            }
            else
            {
                _parent.GetWorldPose(out Vector3 pPos, out Quaternion pRot);
                Vector3 pLossy = _parent.lossyScale;
                _localRotation = Invert(pRot) * worldRot;
                _localPosition = Invert(pRot) * ScaleDivide(worldPos - pPos, pLossy);
                _localScale = pLossy.x == 0f || pLossy.y == 0f || pLossy.z == 0f
                    ? _localScale
                    : new Vector3(lossy.x / pLossy.x, lossy.y / pLossy.y, lossy.z / pLossy.z);
            }
        }

        NotifyParentChanged();
    }

    static bool IsAncestorOf(Transform candidate, Transform node)
    {
        for (Transform t = node; t is not null; t = t._parent)
            if (ReferenceEquals(t, candidate)) return true;
        return false;
    }

    void NotifyParentChanged()
    {
        if (_gameObject is null || !_gameObject.ActiveInHierarchyNow) return;
        NotifySubtreeParentChanged(_gameObject);
    }

    static void NotifySubtreeParentChanged(GameObject go)
    {
        foreach (Component c in go._components.ToArray())
            if (!c.Destroyed) Messages.Send(c, "OnTransformParentChanged");
        foreach (GameObject child in go._children.ToArray())
            if (!child.Destroyed) NotifySubtreeParentChanged(child);
    }

    public int childCount => _gameObject is null ? 0 : CountLiveChildren(_gameObject);

    static int CountLiveChildren(GameObject go)
    {
        int n = 0;
        foreach (GameObject c in go._children) if (!c.Destroyed) n++;
        return n;
    }

    /// <summary>The transform at <paramref name="index"/> among live children, in parenting order.</summary>
    public Transform GetChild(int index)
    {
        if (_gameObject is null) throw new ArgumentOutOfRangeException(nameof(index));
        int i = 0;
        foreach (GameObject child in _gameObject._children)
        {
            if (child.Destroyed) continue;
            if (i == index) return child.transform;
            i++;
        }
        throw new ArgumentOutOfRangeException(nameof(index));
    }

    /// <summary>Topmost ancestor transform (this transform when it has no parent).</summary>
    public Transform root
    {
        get
        {
            Transform t = this;
            while (t._parent is not null) t = t._parent;
            return t;
        }
    }

    public Vector3 localPosition { get => _localPosition; set => _localPosition = value; }
    public Quaternion localRotation { get => _localRotation; set => _localRotation = value; }
    public Vector3 localScale { get => _localScale; set => _localScale = value; }

    /// <summary>World position: parent matrix (rotation and scale included) applied to the local position.</summary>
    public Vector3 position
    {
        get { GetWorldPose(out Vector3 p, out _); return p; }
        set
        {
            if (_parent is null) { _localPosition = value; return; }
            _parent.GetWorldPose(out Vector3 pPos, out Quaternion pRot);
            Vector3 pLossy = _parent.lossyScale;
            _localPosition = Invert(pRot) * ScaleDivide(value - pPos, pLossy);
        }
    }

    /// <summary>World rotation: product of all ancestor rotations.</summary>
    public Quaternion rotation
    {
        get { GetWorldPose(out _, out Quaternion r); return r; }
        set
        {
            if (_parent is null) { _localRotation = value; return; }
            _parent.GetWorldPose(out _, out Quaternion pRot);
            _localRotation = Invert(pRot) * value;
        }
    }

    /// <summary>World scale: column lengths of the world matrix, signed by the local scale signs.</summary>
    public Vector3 lossyScale
    {
        get
        {
            Matrix4x4 m = localToWorldMatrix;
            float sx = ColumnLength(m, 0), sy = ColumnLength(m, 1), sz = ColumnLength(m, 2);
            Vector3 signs = SignProduct();
            return new Vector3(sx * signs.x, sy * signs.y, sz * signs.z);
        }
    }

    static float ColumnLength(Matrix4x4 m, int col) => col switch
    {
        0 => MathF.Sqrt(m.m00 * m.m00 + m.m10 * m.m10 + m.m20 * m.m20),
        1 => MathF.Sqrt(m.m01 * m.m01 + m.m11 * m.m11 + m.m21 * m.m21),
        _ => MathF.Sqrt(m.m02 * m.m02 + m.m12 * m.m12 + m.m22 * m.m22),
    };

    Vector3 SignProduct()
    {
        Vector3 s = new Vector3(Sign(_localScale.x), Sign(_localScale.y), Sign(_localScale.z));
        for (Transform t = _parent; t is not null; t = t._parent)
            s = new Vector3(s.x * Sign(t._localScale.x), s.y * Sign(t._localScale.y), s.z * Sign(t._localScale.z));
        return s;
    }

    static float Sign(float v) => v < 0f ? -1f : 1f;

    /// <summary>Full local-to-world matrix (filled field by field, no engine calls).</summary>
    public Matrix4x4 localToWorldMatrix
    {
        get
        {
            Matrix4x4 m = LocalMatrix();
            return _parent is null ? m : Multiply(_parent.localToWorldMatrix, m);
        }
    }

    Matrix4x4 LocalMatrix()
    {
        Quaternion q = Norm(_localRotation);
        float x = q.x, y = q.y, z = q.z, w = q.w;
        float xx = x * x, yy = y * y, zz = z * z;
        float xy = x * y, xz = x * z, yz = y * z;
        float wx = w * x, wy = w * y, wz = w * z;
        // Rotation basis vectors: first column is X rotated, then Y, then Z (m<row><col>).
        float bx0 = 1f - 2f * (yy + zz), bx1 = 2f * (xy + wz), bx2 = 2f * (xz - wy);
        float by0 = 2f * (xy - wz), by1 = 1f - 2f * (xx + zz), by2 = 2f * (yz + wx);
        float bz0 = 2f * (xz + wy), bz1 = 2f * (yz - wx), bz2 = 1f - 2f * (xx + yy);
        var m = new Matrix4x4
        {
            m00 = bx0 * _localScale.x, m01 = by0 * _localScale.y, m02 = bz0 * _localScale.z, m03 = _localPosition.x,
            m10 = bx1 * _localScale.x, m11 = by1 * _localScale.y, m12 = bz1 * _localScale.z, m13 = _localPosition.y,
            m20 = bx2 * _localScale.x, m21 = by2 * _localScale.y, m22 = bz2 * _localScale.z, m23 = _localPosition.z,
            m30 = 0f, m31 = 0f, m32 = 0f, m33 = 1f,
        };
        return m;
    }

    static Matrix4x4 Multiply(Matrix4x4 a, Matrix4x4 b)
    {
        var r = new Matrix4x4();
        r.m00 = a.m00 * b.m00 + a.m01 * b.m10 + a.m02 * b.m20 + a.m03 * b.m30;
        r.m01 = a.m00 * b.m01 + a.m01 * b.m11 + a.m02 * b.m21 + a.m03 * b.m31;
        r.m02 = a.m00 * b.m02 + a.m01 * b.m12 + a.m02 * b.m22 + a.m03 * b.m32;
        r.m03 = a.m00 * b.m03 + a.m01 * b.m13 + a.m02 * b.m23 + a.m03 * b.m33;
        r.m10 = a.m10 * b.m00 + a.m11 * b.m10 + a.m12 * b.m20 + a.m13 * b.m30;
        r.m11 = a.m10 * b.m01 + a.m11 * b.m11 + a.m12 * b.m21 + a.m13 * b.m31;
        r.m12 = a.m10 * b.m02 + a.m11 * b.m12 + a.m12 * b.m22 + a.m13 * b.m32;
        r.m13 = a.m10 * b.m03 + a.m11 * b.m13 + a.m12 * b.m23 + a.m13 * b.m33;
        r.m20 = a.m20 * b.m00 + a.m21 * b.m10 + a.m22 * b.m20 + a.m23 * b.m30;
        r.m21 = a.m20 * b.m01 + a.m21 * b.m11 + a.m22 * b.m21 + a.m23 * b.m31;
        r.m22 = a.m20 * b.m02 + a.m21 * b.m12 + a.m22 * b.m22 + a.m23 * b.m32;
        r.m23 = a.m20 * b.m03 + a.m21 * b.m13 + a.m22 * b.m23 + a.m23 * b.m33;
        r.m30 = a.m30 * b.m00 + a.m31 * b.m10 + a.m32 * b.m20 + a.m33 * b.m30;
        r.m31 = a.m30 * b.m01 + a.m31 * b.m11 + a.m32 * b.m21 + a.m33 * b.m31;
        r.m32 = a.m30 * b.m02 + a.m31 * b.m12 + a.m32 * b.m22 + a.m33 * b.m32;
        r.m33 = a.m30 * b.m03 + a.m31 * b.m13 + a.m32 * b.m23 + a.m33 * b.m33;
        return r;
    }

    /// <summary>World position and rotation.</summary>
    public void GetPositionAndRotation(out Vector3 position, out Quaternion rotation)
    {
        GetWorldPose(out position, out rotation);
    }

    /// <summary>Sets the world pose.</summary>
    public void SetPositionAndRotation(Vector3 position, Quaternion rotation)
    {
        this.position = position;
        this.rotation = rotation;
    }

    /// <summary>Transforms a local point to world space.</summary>
    public Vector3 TransformPoint(Vector3 point)
    {
        Matrix4x4 m = localToWorldMatrix;
        return new Vector3(
            m.m00 * point.x + m.m01 * point.y + m.m02 * point.z + m.m03,
            m.m10 * point.x + m.m11 * point.y + m.m12 * point.z + m.m13,
            m.m20 * point.x + m.m21 * point.y + m.m22 * point.z + m.m23);
    }

    /// <summary>Inverse of <see cref="TransformPoint(Vector3)"/>.</summary>
    public Vector3 InverseTransformPoint(Vector3 point)
    {
        Matrix4x4 m = localToWorldMatrix;
        Vector3 colX = new Vector3(m.m00, m.m10, m.m20);
        Vector3 colY = new Vector3(m.m01, m.m11, m.m21);
        Vector3 colZ = new Vector3(m.m02, m.m12, m.m22);
        Vector3 d = point - new Vector3(m.m03, m.m13, m.m23);
        // Columns of a TRS matrix are perpendicular; solve with the Gram entries (safe for shear-free matrices).
        float g00 = colX.x * colX.x + colX.y * colX.y + colX.z * colX.z;
        float g11 = colY.x * colY.x + colY.y * colY.y + colY.z * colY.z;
        float g22 = colZ.x * colZ.x + colZ.y * colZ.y + colZ.z * colZ.z;
        float g01 = colX.x * colY.x + colX.y * colY.y + colX.z * colY.z;
        float g02 = colX.x * colZ.x + colX.y * colZ.y + colX.z * colZ.z;
        float g12 = colY.x * colZ.x + colY.y * colZ.y + colZ.z * colZ.z;
        float dx = Dot(colX, d), dy = Dot(colY, d), dz = Dot(colZ, d);
        // The inverse map through basis rows is exact for orthogonal columns; fall through with 3x3 solve for shear.
        if (MathF.Abs(g01) < 1e-6f && MathF.Abs(g02) < 1e-6f && MathF.Abs(g12) < 1e-6f && g00 > 0f && g11 > 0f && g22 > 0f)
            return new Vector3(dx / g00, dy / g11, dz / g22);
        return Solve3(m, d);
    }

    static float Dot(Vector3 a, Vector3 b) => a.x * b.x + a.y * b.y + a.z * b.z;

    static Vector3 Solve3(Matrix4x4 m, Vector3 d)
    {
        float a = m.m00, b = m.m01, c = m.m02;
        float e = m.m10, f = m.m11, g = m.m12;
        float h = m.m20, i = m.m21, j = m.m22;
        float det = a * (f * j - g * i) - b * (e * j - g * h) + c * (e * i - f * h);
        if (MathF.Abs(det) < 1e-12f) return Vector3.zero;
        float inv = 1f / det;
        float x = (d.x * (f * j - g * i) - b * (d.y * j - g * d.z) + c * (d.y * i - f * d.z)) * inv;
        float y = (a * (d.y * j - d.z * g) - d.x * (e * j - g * h) + c * (e * d.z - d.y * h)) * inv;
        float z = (a * (f * d.z - d.y * i) - d.x * (e * i - f * d.y) + b * (e * d.y - f * d.x)) * inv;
        return new Vector3(x, y, z);
    }

    internal void GetWorldPose(out Vector3 pos, out Quaternion rot)
    {
        if (_parent is null)
        {
            pos = _localPosition;
            rot = Norm(_localRotation);
            return;
        }
        _parent.GetWorldPose(out Vector3 pPos, out Quaternion pRot);
        Vector3 pLossy = _parent.lossyScale;
        pos = pPos + pRot * Scale(pLossy, _localPosition);
        rot = Norm(pRot * _localRotation);
    }

    static Vector3 Scale(Vector3 s, Vector3 v) => new Vector3(s.x * v.x, s.y * v.y, s.z * v.z);
    static Vector3 ScaleDivide(Vector3 v, Vector3 s) => new Vector3(
        s.x == 0f ? v.x : v.x / s.x,
        s.y == 0f ? v.y : v.y / s.y,
        s.z == 0f ? v.z : v.z / s.z);

    internal static Quaternion Norm(Quaternion q)
    {
        float len = MathF.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        return len > 1e-12f ? new Quaternion(q.x / len, q.y / len, q.z / len, q.w / len) : Quaternion.identity;
    }

    internal static Quaternion Invert(Quaternion q)
    {
        q = Norm(q);
        return new Quaternion(-q.x, -q.y, -q.z, q.w);
    }
}

/// <summary>Reflection message dispatch: most-derived method wins, lookup cached per type.</summary>
internal static class Messages
{
    static readonly Dictionary<Type, Dictionary<string, MethodInfo>> s_cache = new();

    internal static void Send(object target, string name)
    {
        if (target is null) return;
        MethodInfo m = Find(target.GetType(), name);
        if (m is null) return;
        try { m.Invoke(target, null); }
        catch (TargetInvocationException tie) when (tie.InnerException is not null) { throw tie.InnerException; }
    }

    internal static MethodInfo Find(Type type, string name)
    {
        if (!s_cache.TryGetValue(type, out var byName))
        {
            byName = new Dictionary<string, MethodInfo>();
            s_cache[type] = byName;
        }
        if (byName.TryGetValue(name, out MethodInfo cached)) return cached;
        MethodInfo found = null;
        for (Type t = type; t is not null; t = t.BaseType)
        {
            MethodInfo[] methods = t.GetMethods(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly);
            foreach (MethodInfo candidate in methods)
            {
                if (candidate.Name != name) continue;
                if (candidate.GetParameters().Length != 0) continue;
                found = candidate;
                break;
            }
            if (found is not null) break;
        }
        byName[name] = found;
        return found;
    }
}
