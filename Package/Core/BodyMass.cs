using System; using System.Collections.Generic; using System.Numerics; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Every mass property of one dynamic body, applied in one lock. The same end state as the single setters.</summary>
public struct BodySettings
{
    public float Mass;
    public Vector3 InertiaDiagonal;
    public Quaternion InertiaRotation;
    public float LinearDamping, AngularDamping, GravityFactor, MaxLinearVelocity, MaxAngularVelocity;
    public FrozenAxes Frozen;
    public bool AllowSleep;
    public int VelocitySteps, PositionSteps;
}

/// <summary>Mass, inertia, damping, gravity factor, frozen axes and max angular velocity for one body, Unity-Rigidbody style.</summary>
public sealed unsafe class BodyMass
{
    readonly WorldContext _context;
    readonly Entry[] _entries;
    readonly List<uint> _frozenBodies = new();

    struct Entry
    {
        public uint Body;
        public float Mass;
        public bool HasMass;
        public Vector3 InertiaDiagonal;
        public Quaternion InertiaRotation;
        public bool HasInertia;
        public FrozenAxes Frozen;
        public bool HasFrozen;
        // Position in _frozenBodies plus one; 0 when not listed.
        public int FrozenAt;
    }

    public BodyMass(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _entries = new Entry[context.Settings.MaxBodies];
    }

    Entry GetEntry(BodyId body)
    {
        int i = body.Index;
        if (i < 0 || i >= _entries.Length)
            throw new InvalidOperationException($"Body {body.Value} is outside this world's body table.");
        ref Entry e = ref _entries[i];
        if (e.Body != body.Value)
            e = new Entry { Body = body.Value };
        return e;
    }

    void StoreEntry(BodyId body, Entry entry)
    {
        int i = body.Index;
        if (i < 0 || i >= _entries.Length)
            throw new InvalidOperationException($"Body {body.Value} is outside this world's body table.");
        _entries[i] = entry;
    }

    readonly struct BodyLock : IDisposable
    {
        readonly WorldContext _context;
        readonly IntPtr _lock;
        public readonly IntPtr Body;
        public readonly IntPtr Props;

        public BodyLock(WorldContext context, BodyId body)
        {
            _context = context;
            _lock = JoltPhysics.BodyLockInterface_LockWrite(context.HitLocks, body.Value);
            try
            {
                Body = JoltPhysics.BodyLockWrite_GetBody(_lock);
                if (Body == IntPtr.Zero) throw new InvalidOperationException($"Body {body.Value} was not found.");
                if (JoltPhysics.Body_GetMotionType(Body) == MotionType.Static)
                    throw new InvalidOperationException($"Body {body.Value} is static and has no mass properties.");
                Props = JoltPhysics.Body_GetMotionProperties(Body);
            }
            catch
            {
                JoltPhysics.BodyLockInterface_UnlockWrite(_context.HitLocks, _lock);
                throw;
            }
        }

        public void Dispose() => JoltPhysics.BodyLockInterface_UnlockWrite(_context.HitLocks, _lock);
    }

    static Mat44 ScaleInertia(Mat44 inertia, float scale)
    {
        inertia.M_0 *= scale; inertia.M_1 *= scale; inertia.M_2 *= scale; inertia.M_3 *= scale;
        inertia.M_4 *= scale; inertia.M_5 *= scale; inertia.M_6 *= scale; inertia.M_7 *= scale;
        inertia.M_8 *= scale; inertia.M_9 *= scale; inertia.M_10 *= scale; inertia.M_11 *= scale;
        inertia.M_12 *= scale; inertia.M_13 *= scale; inertia.M_14 *= scale; inertia.M_15 *= scale;
        return inertia;
    }

    static AllowedDOFs AllowedFor(FrozenAxes frozen)
    {
        AllowedDOFs allowed = AllowedDOFs.All & ~(AllowedDOFs)(int)frozen;
        return allowed == 0 ? AllowedDOFs.TranslationX : allowed;
    }

    static Mat44 ValidInertiaMatrix(Entry e)
    {
        float dx = e.InertiaDiagonal.X > 0f ? e.InertiaDiagonal.X : 1f;
        float dy = e.InertiaDiagonal.Y > 0f ? e.InertiaDiagonal.Y : 1f;
        float dz = e.InertiaDiagonal.Z > 0f ? e.InertiaDiagonal.Z : 1f;
        Quat q = e.InertiaRotation.ToQuat();
        float x = q.X, y = q.Y, z = q.Z, w = q.W;
        float xx = x * x, yy = y * y, zz = z * z;
        float xy = x * y, xz = x * z, yz = y * z;
        float xw = x * w, yw = y * w, zw = z * w;
        float m00 = 1f - 2f * (yy + zz);
        float m01 = 2f * (xy - zw);
        float m02 = 2f * (xz + yw);
        float m10 = 2f * (xy + zw);
        float m11 = 1f - 2f * (xx + zz);
        float m12 = 2f * (yz - xw);
        float m20 = 2f * (xz - yw);
        float m21 = 2f * (yz + xw);
        float m22 = 1f - 2f * (xx + yy);
        Mat44 r;
        r.M_0 = m00 * dx * m00 + m01 * dy * m01 + m02 * dz * m02;
        r.M_1 = m00 * dx * m10 + m01 * dy * m11 + m02 * dz * m12;
        r.M_2 = m00 * dx * m20 + m01 * dy * m21 + m02 * dz * m22;
        r.M_3 = 0f;
        r.M_4 = m10 * dx * m00 + m11 * dy * m01 + m12 * dz * m02;
        r.M_5 = m10 * dx * m10 + m11 * dy * m11 + m12 * dz * m12;
        r.M_6 = m10 * dx * m20 + m11 * dy * m21 + m12 * dz * m22;
        r.M_7 = 0f;
        r.M_8 = m20 * dx * m00 + m21 * dy * m01 + m22 * dz * m02;
        r.M_9 = m20 * dx * m10 + m21 * dy * m11 + m22 * dz * m12;
        r.M_10 = m20 * dx * m20 + m21 * dy * m21 + m22 * dz * m22;
        r.M_11 = 0f;
        r.M_12 = 0f; r.M_13 = 0f; r.M_14 = 0f; r.M_15 = 1f;
        return r;
    }

    static void ApplyCustomInertia(IntPtr props, Entry e)
    {
        Vec3 invDiag = new Vec3
        {
            X = e.InertiaDiagonal.X > 0f ? 1f / e.InertiaDiagonal.X : 0f,
            Y = e.InertiaDiagonal.Y > 0f ? 1f / e.InertiaDiagonal.Y : 0f,
            Z = e.InertiaDiagonal.Z > 0f ? 1f / e.InertiaDiagonal.Z : 0f
        };
        Quat q = e.InertiaRotation.ToQuat();
        JoltPhysics.MotionProperties_SetInverseInertia(props, &invDiag, &q);
    }

    void ApplyMassProperties(IntPtr props, Entry e, AllowedDOFs allowed, Mat44 inertia, float mass)
    {
        MassProperties mp = default;
        mp.Mass = mass;
        mp.Inertia = inertia;
        JoltPhysics.MotionProperties_SetMassProperties(props, allowed, &mp);
        if (e.HasInertia) ApplyCustomInertia(props, e);
        if ((int)e.Frozen == 63) JoltPhysics.MotionProperties_SetInverseMass(props, 0f);
    }

    void ApplyShapeMassProperties(IntPtr b, IntPtr props, Entry e, AllowedDOFs allowed)
    {
        IntPtr shape = JoltPhysics.Body_GetShape(b);
        float shapeMass; Mat44 shapeInertia;
        JoltPhysics.Shape_GetMassProperties(shape, &shapeMass, &shapeInertia);
        if (shapeMass <= 0f) shapeMass = 1f;
        float invMass = JoltPhysics.MotionProperties_GetInverseMass(props);
        float currentMass = invMass > 0f ? 1f / invMass : shapeMass;
        float mass = e.HasMass ? e.Mass : currentMass;
        Mat44 inertia;
        if (e.HasInertia) inertia = ValidInertiaMatrix(e);
        else inertia = ScaleInertia(shapeInertia, mass / shapeMass);
        ApplyMassProperties(props, e, allowed, inertia, mass);
    }

    // The entry must already be stored. Entries of bodies replaced in their slot have FrozenAt 0.
    void RememberFrozen(BodyId body, Entry entry)
    {
        if (body.Value == BodyId.None.Value) return;
        if (entry.Frozen == FrozenAxes.None)
        {
            if (entry.FrozenAt == 0) return;
            int at = entry.FrozenAt - 1;
            if (at < 0 || at >= _frozenBodies.Count || _frozenBodies[at] != body.Value)
            {
                _entries[body.Index].FrozenAt = 0;
                return;
            }
            RemoveFrozenAt(at);
            if (_entries[body.Index].Body == body.Value) _entries[body.Index].FrozenAt = 0;
        }
        else if (entry.FrozenAt == 0)
        {
            _frozenBodies.Add(body.Value);
            _entries[body.Index].FrozenAt = _frozenBodies.Count;
        }
    }

    void RemoveFrozenAt(int at)
    {
        int last = _frozenBodies.Count - 1;
        uint moved = _frozenBodies[last];
        _frozenBodies.RemoveAt(last);
        if (at != last)
        {
            _frozenBodies[at] = moved;
            var movedBody = new BodyId(moved);
            if (movedBody.IsValid && movedBody.Index >= 0 && movedBody.Index < _entries.Length && _entries[movedBody.Index].Body == moved)
                _entries[movedBody.Index].FrozenAt = at + 1;
        }
    }

    public void SetMass(BodyId body, float mass)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        if (mass <= 0f || float.IsNaN(mass) || float.IsInfinity(mass))
            throw new ArgumentOutOfRangeException(nameof(mass), "Mass must be a positive finite number.");
        using var locked = new BodyLock(_context, body);
        Entry e = GetEntry(body);
        AllowedDOFs allowed = e.HasFrozen ? AllowedFor(e.Frozen) : JoltPhysics.MotionProperties_GetAllowedDOFs(locked.Props);
        e.Mass = mass; e.HasMass = true;
        StoreEntry(body, e);
        ApplyShapeMassProperties(locked.Body, locked.Props, e, allowed);
    }

    public void SetInertia(BodyId body, Vector3 diagonal, Quaternion rotation)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        if (diagonal.X < 0f || diagonal.Y < 0f || diagonal.Z < 0f || float.IsNaN(diagonal.X) || float.IsNaN(diagonal.Y) || float.IsNaN(diagonal.Z))
            throw new ArgumentOutOfRangeException(nameof(diagonal), "Inertia diagonal components cannot be negative.");
        using var locked = new BodyLock(_context, body);
        Entry e = GetEntry(body);
        e.InertiaDiagonal = diagonal; e.InertiaRotation = rotation; e.HasInertia = true;
        StoreEntry(body, e);
        ApplyCustomInertia(locked.Props, e);
    }

    public float GetMass(BodyId body)
    {
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        Entry e = GetEntry(body);
        if (e.HasMass) return e.Mass;
        _context.ThrowIfStepping();
        IntPtr lockPtr = JoltPhysics.BodyLockInterface_LockRead(_context.HitLocks, body.Value);
        try
        {
            IntPtr b = JoltPhysics.BodyLockRead_GetBody(lockPtr);
            if (b == IntPtr.Zero) throw new InvalidOperationException($"Body {body.Value} was not found.");
            if (JoltPhysics.Body_GetMotionType(b) == MotionType.Static)
                throw new InvalidOperationException($"Body {body.Value} is static and has no mass properties.");
            IntPtr props = JoltPhysics.Body_GetMotionProperties(b);
            float inv = JoltPhysics.MotionProperties_GetInverseMass(props);
            return inv > 0f ? 1f / inv : 0f;
        }
        finally { JoltPhysics.BodyLockInterface_UnlockRead(_context.HitLocks, lockPtr); }
    }

    public void SetDamping(BodyId body, float linear, float angular)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        if (linear < 0f || angular < 0f)
            throw new ArgumentOutOfRangeException(nameof(linear), "Damping cannot be negative.");
        using var locked = new BodyLock(_context, body);
        JoltPhysics.MotionProperties_SetLinearDamping(locked.Props, linear);
        JoltPhysics.MotionProperties_SetAngularDamping(locked.Props, angular);
    }

    public void SetSolverSteps(BodyId body, int velocity, int position)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        using var locked = new BodyLock(_context, body);
        JoltPhysics.MotionProperties_SetNumVelocityStepsOverride(locked.Props, (uint)Math.Clamp(velocity, 0, 255));
        JoltPhysics.MotionProperties_SetNumPositionStepsOverride(locked.Props, (uint)Math.Clamp(position, 0, 255));
    }

    public void SetAllowSleep(BodyId body, bool on)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        using (var locked = new BodyLock(_context, body))
            JoltPhysics.Body_SetAllowSleeping(locked.Body, on ? 1 : 0);
        if (!on) JoltPhysics.BodyInterface_ActivateBody(_context.HitBodies, body.Value);
    }

    public void SetGravityFactor(BodyId body, float factor)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        using var locked = new BodyLock(_context, body);
        JoltPhysics.MotionProperties_SetGravityFactor(locked.Props, factor);
    }

    public void SetFrozenAxes(BodyId body, FrozenAxes frozen)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        using var locked = new BodyLock(_context, body);
        Entry e = GetEntry(body);
        e.Frozen = frozen; e.HasFrozen = true;
        StoreEntry(body, e);
        RememberFrozen(body, e);
        e = _entries[body.Index];
        ApplyShapeMassProperties(locked.Body, locked.Props, e, AllowedFor(frozen));
    }

    public void SetMaxAngularVelocity(BodyId body, float radiansPerSecond)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        using var locked = new BodyLock(_context, body);
        JoltPhysics.MotionProperties_SetMaxAngularVelocity(locked.Props, radiansPerSecond);
    }

    public void Apply(BodyId body, in BodySettings settings)
    {
        _context.ThrowIfStepping();
        if (!body.IsValid) throw new InvalidOperationException("Body id is invalid.");
        if (settings.Mass <= 0f || float.IsNaN(settings.Mass) || float.IsInfinity(settings.Mass))
            throw new ArgumentOutOfRangeException(nameof(settings), "Mass must be a positive finite number.");
        if (settings.InertiaDiagonal.X < 0f || settings.InertiaDiagonal.Y < 0f || settings.InertiaDiagonal.Z < 0f
            || float.IsNaN(settings.InertiaDiagonal.X) || float.IsNaN(settings.InertiaDiagonal.Y) || float.IsNaN(settings.InertiaDiagonal.Z))
            throw new ArgumentOutOfRangeException(nameof(settings), "Inertia diagonal components cannot be negative.");
        if (settings.LinearDamping < 0f || settings.AngularDamping < 0f)
            throw new ArgumentOutOfRangeException(nameof(settings), "Damping cannot be negative.");
        using (var locked = new BodyLock(_context, body))
        {
            Entry e = GetEntry(body);
            e.Mass = settings.Mass; e.HasMass = true;
            e.InertiaDiagonal = settings.InertiaDiagonal; e.InertiaRotation = settings.InertiaRotation; e.HasInertia = true;
            e.Frozen = settings.Frozen; e.HasFrozen = true;
            StoreEntry(body, e);
            ApplyShapeMassProperties(locked.Body, locked.Props, e, AllowedFor(settings.Frozen));
            JoltPhysics.MotionProperties_SetLinearDamping(locked.Props, settings.LinearDamping);
            JoltPhysics.MotionProperties_SetAngularDamping(locked.Props, settings.AngularDamping);
            JoltPhysics.MotionProperties_SetNumVelocityStepsOverride(locked.Props, (uint)Math.Clamp(settings.VelocitySteps, 0, 255));
            JoltPhysics.MotionProperties_SetNumPositionStepsOverride(locked.Props, (uint)Math.Clamp(settings.PositionSteps, 0, 255));
            JoltPhysics.Body_SetAllowSleeping(locked.Body, settings.AllowSleep ? 1 : 0);
            JoltPhysics.MotionProperties_SetGravityFactor(locked.Props, settings.GravityFactor);
            JoltPhysics.MotionProperties_SetMaxAngularVelocity(locked.Props, settings.MaxAngularVelocity);
            JoltPhysics.MotionProperties_SetMaxLinearVelocity(locked.Props, settings.MaxLinearVelocity);
            RememberFrozen(body, e);
        }
        if (!settings.AllowSleep) JoltPhysics.BodyInterface_ActivateBody(_context.HitBodies, body.Value);
    }

    /// <summary>
    /// Zeroes frozen components of linear and angular velocity (world axes).
    /// Jolt keeps a velocity that was set directly on a frozen axis, so call
    /// this once before every step for bodies frozen with <see cref="SetFrozenAxes"/>.
    /// </summary>
    public void HoldFrozenAxes()
    {
        _context.ThrowIfStepping();
        IntPtr bodies = _context.BodiesNoLock;
        for (int i = _frozenBodies.Count - 1; i >= 0; i--)
        {
            uint value = _frozenBodies[i];
            if (!JoltPhysics.BodyInterface_IsAdded(bodies, value))
            {
                RemoveFrozenAt(i);
                ref Entry gone = ref _entries[new BodyId(value).Index];
                if (gone.Body == value) gone.FrozenAt = 0; // it may come back
                continue;
            }
            if (!JoltPhysics.BodyInterface_IsActive(bodies, value)) continue;
            var body = new BodyId(value);
            Entry e = GetEntry(body);
            if (!e.HasFrozen || e.Frozen == FrozenAxes.None || e.FrozenAt != i + 1) continue;

            if (((int)e.Frozen & 7) != 0)
            {
                Vector3 v = JoltPhysics.BodyInterface_GetLinearVelocity(bodies, value).ToNumerics();
                if ((e.Frozen & FrozenAxes.MoveX) != FrozenAxes.None) v.X = 0f;
                if ((e.Frozen & FrozenAxes.MoveY) != FrozenAxes.None) v.Y = 0f;
                if ((e.Frozen & FrozenAxes.MoveZ) != FrozenAxes.None) v.Z = 0f;
                JoltPhysics.BodyInterface_SetLinearVelocity(bodies, value, v.ToVec3());
            }
            if (((int)e.Frozen & 56) != 0)
            {
                Vector3 v = JoltPhysics.BodyInterface_GetAngularVelocity(bodies, value).ToNumerics();
                if ((e.Frozen & FrozenAxes.TurnX) != FrozenAxes.None) v.X = 0f;
                if ((e.Frozen & FrozenAxes.TurnY) != FrozenAxes.None) v.Y = 0f;
                if ((e.Frozen & FrozenAxes.TurnZ) != FrozenAxes.None) v.Z = 0f;
                JoltPhysics.BodyInterface_SetAngularVelocity(bodies, value, v.ToVec3());
            }
        }
    }
}
