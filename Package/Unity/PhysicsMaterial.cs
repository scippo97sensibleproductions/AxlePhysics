using System;
using UnityEngine;

namespace AxlePhysics.Unity;

/// <summary>Friction and bounce of a surface.</summary>
public sealed class PhysicsMaterial : ScriptableObject
{
    [SerializeField] internal float m_DynamicFriction = 0.6f, m_StaticFriction = 0.6f, m_Bounciness;
    [SerializeField] internal PhysicsMaterialCombine m_FrictionCombine, m_BounceCombine;

    // The name from the named constructor, kept until the object exists. Setting Object.name in a ScriptableObject
    // constructor is illegal (it needs the native object), and OnEnable never runs for a just-constructed object,
    // so the name is only applied when this material is enabled. A private field is not serialized by default.
    [NonSerialized] string _pendingName;

    /// <summary>Creates a material with Unity's defaults (0.6 / 0.6 / 0, average).</summary>
    public PhysicsMaterial()
    {
    }

    /// <summary>Creates a material with the given name; applied when the material is enabled. See <see cref="_pendingName"/>.</summary>
    public PhysicsMaterial(string name)
    {
        _pendingName = name;
    }

    /// <summary>What <c>new PhysicsMaterial(name)</c> is with Unity's own type: ours is a ScriptableObject, which Unity wants created this way.</summary>
    public static PhysicsMaterial Create(string name = "")
    {
        var material = CreateInstance<PhysicsMaterial>();
        material.name = name;
        return material;
    }

    void OnEnable()
    {
        if (!string.IsNullOrEmpty(_pendingName))
        {
            name = _pendingName;
            _pendingName = null;
        }
    }

    /// <summary>Raised on the main thread after any value changed; colliders using this material re-read it.</summary>
    internal event Action<PhysicsMaterial> Changed;

    /// <summary>Raised after a value actually changed; unchanged assignments are silent.</summary>
    void NotifyChanged()
    {
        Action<PhysicsMaterial> changed = Changed;
        if (changed != null)
            changed(this);
    }

    /// <summary>The friction used when already moving; clamped to be non-negative.</summary>
    public float dynamicFriction
    {
        get => m_DynamicFriction;
        set
        {
            float clamped = ClampFriction(value);
            if (m_DynamicFriction == clamped) return;
            m_DynamicFriction = clamped;
            NotifyChanged();
        }
    }


    /// <summary>The friction coefficient used when an object is lying on a surface; clamped to be non-negative.</summary>
    public float staticFriction
    {
        get => m_StaticFriction;
        set
        {
            float clamped = ClampFriction(value);
            if (m_StaticFriction == clamped) return;
            m_StaticFriction = clamped;
            NotifyChanged();
        }
    }

    /// <summary>How bouncy the surface is; clamped to 0..1.</summary>
    public float bounciness
    {
        get => m_Bounciness;
        set
        {
            float clamped = ClampBounciness(value);
            if (m_Bounciness == clamped) return;
            m_Bounciness = clamped;
            NotifyChanged();
        }
    }

    /// <summary>Determines how the friction is combined.</summary>
    public PhysicsMaterialCombine frictionCombine
    {
        get => m_FrictionCombine;
        set
        {
            if (m_FrictionCombine == value) return;
            m_FrictionCombine = value;
            NotifyChanged();
        }
    }

    /// <summary>Determines how the bounciness is combined.</summary>
    public PhysicsMaterialCombine bounceCombine
    {
        get => m_BounceCombine;
        set
        {
            if (m_BounceCombine == value) return;
            m_BounceCombine = value;
            NotifyChanged();
        }
    }

    static float ClampFriction(float value)
    {
        if (float.IsNaN(value)) return 0f;
        return value < 0f ? 0f : value;
    }

    static float ClampBounciness(float value)
    {
        if (float.IsNaN(value) || value < 0f) return 0f;
        return value > 1f ? 1f : value;
    }

    /// <summary>Clamps the serialized values and tells colliders using this material to re-read them.</summary>
    void OnValidate()
    {
        m_DynamicFriction = ClampFriction(m_DynamicFriction);
        m_StaticFriction = ClampFriction(m_StaticFriction);
        m_Bounciness = ClampBounciness(m_Bounciness);
        NotifyChanged();
    }

    internal SurfaceMaterial ToCore() => new SurfaceMaterial(
        m_StaticFriction,
        m_DynamicFriction,
        m_Bounciness,
        MapCombine(m_FrictionCombine),
        MapCombine(m_BounceCombine));

    // Unity's numeric order (Average, Multiply, Minimum, Maximum) differs from Core's (Average, Minimum, Multiply, Maximum);
    // unknown values from a cast read as Average, as Core does.
    static CombineMode MapCombine(PhysicsMaterialCombine mode) => mode switch
    {
        PhysicsMaterialCombine.Average => CombineMode.Average,
        PhysicsMaterialCombine.Minimum => CombineMode.Minimum,
        PhysicsMaterialCombine.Multiply => CombineMode.Multiply,
        PhysicsMaterialCombine.Maximum => CombineMode.Maximum,
        _ => CombineMode.Average,
    };
}
