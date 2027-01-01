using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Edits one contact pair. Called from Jolt worker threads; plain data only, no world access.</summary>
public interface IContactEditor { void Edit(ref EditableContact contact); }

/// <summary>Edits one contact pair's points and solver settings. Valid only during <see cref="IContactEditor.Edit"/>.
/// Non-finite values assigned here are ignored, so they never reach the solver.</summary>
public unsafe struct EditableContact
{
    public const float IgnoredSeparation = 10f;

    readonly ManifoldView _manifold;
    readonly ContactSettings* _settings;
    readonly IntPtr _body1;
    readonly IntPtr _body2;

    public BodyId BodyA { get; }
    public BodyId BodyB { get; }
    public ColliderId ColliderA { get; }
    public ColliderId ColliderB { get; }
    public Pose PoseA => ReadPose(_body1);
    public Pose PoseB => ReadPose(_body2);
    public Vector3 VelocityA { get; }
    public Vector3 VelocityB { get; }
    public Vector3 AngularVelocityA { get; }
    public Vector3 AngularVelocityB { get; }
    public int PointCount { get; }

    internal EditableContact(IntPtr body1, IntPtr body2, IntPtr manifold, ContactSettings* settings, in ContactRecord record)
    {
        _manifold = new ManifoldView(manifold);
        ManifoldPointer = manifold;
        _settings = settings;
        _body1 = body1;
        _body2 = body2;
        BodyA = record.BodyA;
        BodyB = record.BodyB;
        ColliderA = record.ColliderA;
        ColliderB = record.ColliderB;
        VelocityA = record.VelocityA;
        VelocityB = record.VelocityB;
        AngularVelocityA = record.AngularVelocityA;
        AngularVelocityB = record.AngularVelocityB;
        PointCount = Math.Min(record.PointCount, 4);
    }

    internal IntPtr ManifoldPointer { get; }

    static bool IsFinite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);

    static Pose ReadPose(IntPtr body)
    {
        RVec3 position; JoltPhysics.Body_GetPosition(body, &position);
        Quat rotation; JoltPhysics.Body_GetRotation(body, &rotation);
        return new Pose(position.ToNumerics(), rotation.ToNumerics());
    }

    void CheckIndex(int i)
    {
        if ((uint)i >= (uint)PointCount) throw new ArgumentOutOfRangeException(nameof(i));
    }

    public Vector3 GetPoint(int i)
    {
        CheckIndex(i);
        return _manifold.GetPoint(i);
    }

    public void SetPoint(int i, Vector3 point)
    {
        CheckIndex(i);
        if (!IsFinite(point)) return;
        Vector3 on1 = _manifold.ReadOn1(i);
        Vector3 on2 = _manifold.ReadOn2(i);
        Vector3 delta = point - (on1 + on2) * 0.5f;
        _manifold.WriteOn1(i, on1 + delta);
        _manifold.WriteOn2(i, on2 + delta);
    }

    public float GetSeparation(int i)
    {
        CheckIndex(i);
        return _manifold.GetSeparation(i);
    }

    public void SetSeparation(int i, float separation)
    {
        CheckIndex(i);
        if (!float.IsFinite(separation)) return;
        Vector3 middle = _manifold.GetPoint(i);
        Vector3 half = _manifold.JoltNormal * (separation * 0.5f);
        _manifold.WriteOn1(i, middle - half);
        _manifold.WriteOn2(i, middle + half);
    }

    /// <summary>Our normal, from body B to body A; Jolt's stored normal is its negative.</summary>
    public Vector3 Normal
    {
        get => _manifold.Normal;
        set
        {
            float lengthSquared = value.LengthSquared();
            if (!float.IsFinite(lengthSquared) || lengthSquared <= 0f) return;
            Vector3 newJoltNormal = -(value / MathF.Sqrt(lengthSquared));
            for (int i = 0; i < PointCount; i++)
            {
                Vector3 on1 = _manifold.ReadOn1(i);
                Vector3 on2 = _manifold.ReadOn2(i);
                float separation = Vector3.Dot(on2 - on1, _manifold.JoltNormal);
                Vector3 middle = (on1 + on2) * 0.5f;
                Vector3 half = newJoltNormal * (separation * 0.5f);
                _manifold.WriteOn1(i, middle - half);
                _manifold.WriteOn2(i, middle + half);
            }
            _manifold.WriteJoltNormal(newJoltNormal);
        }
    }

    public void Ignore(int i) => SetSeparation(i, IgnoredSeparation);
    public bool IsIgnored(int i) => GetSeparation(i) >= 9f;

    public float Friction
    {
        get => _settings == null ? 0f : _settings->CombinedFriction;
        set { if (_settings != null && float.IsFinite(value)) _settings->CombinedFriction = value; }
    }

    public float Bounce
    {
        get => _settings == null ? 0f : _settings->CombinedRestitution;
        set { if (_settings != null && float.IsFinite(value)) _settings->CombinedRestitution = value; }
    }

    public float InverseMassScaleA
    {
        get => _settings == null ? 0f : _settings->InvMassScale1;
        set { if (_settings != null && float.IsFinite(value)) _settings->InvMassScale1 = value; }
    }

    public float InverseMassScaleB
    {
        get => _settings == null ? 0f : _settings->InvMassScale2;
        set { if (_settings != null && float.IsFinite(value)) _settings->InvMassScale2 = value; }
    }

    public float InverseInertiaScaleA
    {
        get => _settings == null ? 0f : _settings->InvInertiaScale1;
        set { if (_settings != null && float.IsFinite(value)) _settings->InvInertiaScale1 = value; }
    }

    public float InverseInertiaScaleB
    {
        get => _settings == null ? 0f : _settings->InvInertiaScale2;
        set { if (_settings != null && float.IsFinite(value)) _settings->InvInertiaScale2 = value; }
    }

    /// <summary>Wanted velocity of A relative to B along the surface.</summary>
    public Vector3 TargetVelocity
    {
        get => _settings == null ? Vector3.Zero : _settings->RelativeLinearSurfaceVelocity.ToNumerics();
        set { if (_settings != null && IsFinite(value)) _settings->RelativeLinearSurfaceVelocity = value.ToVec3(); }
    }
}
