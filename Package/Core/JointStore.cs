using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>What a joint axis does at its limits.</summary>
public enum JointAxisMode : byte { Free, Limited, Locked }
/// <summary>How a joint motor drives an axis.</summary>
public enum JointMotor : byte { Off, Velocity, Position }
/// <summary>Soft-limit spring. Stiffness 0 is a hard limit. Stiffness in N/m or N*m/rad, damping in N*s/m or N*m*s/rad.</summary>
public record struct JointSpring(float Stiffness, float Damping);
/// <summary>Motor spring and force cap for one axis. MaxForce is clamped to 1e30; infinity is not allowed.</summary>
public record struct JointDriveDesc(JointMotor Mode, float Stiffness, float Damping, float MaxForce);
/// <summary>One axis: mode, limit range in metres or radians, and its motor drive.</summary>
public record struct JointAxisDesc(JointAxisMode Mode, float Min, float Max, JointDriveDesc Drive);
/// <summary>Distance limits in metres, through a spring. Stiffness 0 is a hard limit.</summary>
public record struct DistanceRange(float Min, float Max, JointSpring Spring);
/// <summary>Full description of one six-degree-of-freedom joint. Frames are relative to each body's origin (GetPose); X is the twist axis. Swing limits must lie within -pi..pi.</summary>
public record struct JointDesc
{
    /// <summary>First body. <see cref="BodyId.None"/> means the world; then FrameA is in world space.</summary>
    public BodyId BodyA;
    /// <summary>Second body. <see cref="BodyId.None"/> means the world; then FrameB is in world space.</summary>
    public BodyId BodyB;
    /// <summary>Joint frame relative to each body's origin. X is the twist axis.</summary>
    public Pose FrameA, FrameB;
    /// <summary>Linear axes in metres, then twist and swing axes in radians.</summary>
    public JointAxisDesc X, Y, Z, TwistX, SwingY, SwingZ;
    /// <summary>Spring for the linear limit stops. Stiffness 0 is a hard limit.</summary>
    public JointSpring LinearLimitSpring;
    /// <summary>When false, <see cref="JointStore.Connected"/> reports the pair. Such bodies do not collide.</summary>
    public bool BodiesCollide;
    /// <summary>When set, a distance joint instead of a six-axis one: only BodyA, BodyB, the positions of FrameA/FrameB, this range and BodiesCollide count. Min and Max clamp to 0 or more, Max to at least Min.</summary>
    public DistanceRange? Distance;
}
/// <summary>Handle of one joint. Carries a generation, so a stale id does nothing.</summary>
public readonly record struct JointId(uint Value)
{
    public bool IsValid => Value != 0;
    public static JointId None => default;
}

/// <summary>Six-degree-of-freedom and distance joints between two bodies, or one body and the world.</summary>
public sealed unsafe class JointStore : IDisposable
{
    sealed class Slot
    {
        public bool Alive;
        public uint Generation = 1;
        public IntPtr Constraint;
        public BodyId BodyA, BodyB;
        public bool Collides;
        public bool IsDistance; // SixDOF calls on a distance constraint crash: never call them then.
        public Vector3 TargetPosition;
        public Quaternion TargetRotation = Quaternion.Identity;
        public Vector3 TargetLinearVelocity, TargetAngularVelocity;
    }

    readonly WorldContext context;
    readonly BodyStore bodies;
    readonly List<Slot> slots = new();
    readonly Stack<int> freeSlots = new();
    // Slot indices of each body's living joints; invalid (world) bodies are never listed.
    readonly Dictionary<BodyId, List<int>> jointsByBody = new();
    readonly List<List<int>> jointListPool = new();
    readonly List<int> removeScratch = new();
    // Pairs linked by a joint with BodiesCollide == false, refcounted. Only changes between
    // steps (every mutator calls ThrowIfStepping), so Connected can read it lock-free mid-step.
    readonly Dictionary<ulong, int> noCollidePairs = new();
    // Fallback world anchor, created lazily only if Jolt refuses an invalid body id.
    BodyId worldBody = BodyId.None;
    IntPtr worldShape;
    bool disposed;

    public JointStore(WorldContext context, BodyStore bodies)
    {
        this.context = context ?? throw new ArgumentNullException(nameof(context));
        this.bodies = bodies ?? throw new ArgumentNullException(nameof(bodies));
    }

    public int Count { get; private set; }

    public JointId Create(in JointDesc desc)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (!desc.BodyA.IsValid && !desc.BodyB.IsValid)
            throw new ArgumentException("A joint needs at least one body; BodyA or BodyB may be the world (BodyId.None), not both.", nameof(desc));
        if (desc.BodyA.IsValid && desc.BodyA == desc.BodyB)
            throw new ArgumentException("A joint cannot connect a body to itself.", nameof(desc));

        IntPtr constraint = CreateNative(in desc);
        int index;
        Slot slot;
        if (freeSlots.Count > 0)
        {
            index = freeSlots.Pop();
            slot = slots[index];
        }
        else
        {
            index = slots.Count;
            if (index > 0xFFFF) { RemoveNative(constraint); throw new InvalidOperationException("A world holds at most 65536 joints."); }
            slot = new Slot();
            slots.Add(slot);
        }
        slot.Alive = true;
        slot.Constraint = constraint;
        slot.BodyA = desc.BodyA;
        slot.BodyB = desc.BodyB;
        slot.Collides = desc.BodiesCollide;
        slot.IsDistance = desc.Distance.HasValue;
        slot.TargetPosition = Vector3.Zero;
        slot.TargetRotation = Quaternion.Identity;
        slot.TargetLinearVelocity = Vector3.Zero;
        slot.TargetAngularVelocity = Vector3.Zero;
        Count++;
        AddToIndex(desc.BodyA, index);
        if (desc.BodyB != desc.BodyA) AddToIndex(desc.BodyB, index);
        if (!desc.BodiesCollide) AddPair(desc.BodyA, desc.BodyB);
        ApplyTargets(constraint, slot);
        Wake(slot);
        return new JointId((slot.Generation << 16) | (uint)index);
    }

    /// <summary>Same bodies only: destroys and recreates the native constraint, the id stays. The last drive target and velocity are set again.</summary>
    public void Update(JointId joint, in JointDesc desc)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (!TryGet(joint, out _, out Slot slot)) return;
        if (desc.BodyA != slot.BodyA || desc.BodyB != slot.BodyB)
            throw new ArgumentException("Update cannot change the bodies of a joint; destroy and recreate it instead.", nameof(desc));

        IntPtr constraint = CreateNative(in desc);
        RemoveNative(slot.Constraint);
        if (slot.Collides != desc.BodiesCollide)
        {
            if (slot.Collides) AddPair(slot.BodyA, slot.BodyB);
            else RemovePair(slot.BodyA, slot.BodyB);
            slot.Collides = desc.BodiesCollide;
        }
        slot.Constraint = constraint;
        slot.BodyA = desc.BodyA;
        slot.BodyB = desc.BodyB;
        slot.IsDistance = desc.Distance.HasValue;
        ApplyTargets(constraint, slot);
        Wake(slot);
    }

    /// <summary>Unknown or stale id: nothing.</summary>
    public void Destroy(JointId joint)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (!TryGet(joint, out int index, out Slot slot)) return;
        BodyId a = slot.BodyA, b = slot.BodyB;
        if (!slot.Collides) RemovePair(a, b);
        RemoveNative(slot.Constraint);
        Retire(index, slot);
        WakeOne(a);
        WakeOne(b);
    }

    /// <summary>Destroys every joint of the body.</summary>
    public void RemoveAll(BodyId body)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (!body.IsValid) return;
        if (!jointsByBody.TryGetValue(body, out List<int> list) || list.Count == 0) return;
        removeScratch.Clear();
        removeScratch.AddRange(list);
        removeScratch.Sort();
        foreach (int i in removeScratch)
        {
            Slot slot = slots[i];
            BodyId other = slot.BodyA == body ? slot.BodyB : slot.BodyA;
            if (!slot.Collides) RemovePair(slot.BodyA, slot.BodyB);
            RemoveNative(slot.Constraint);
            Retire(i, slot);
            WakeOne(other);
        }
        removeScratch.Clear();
    }

    /// <summary>Drive target of B's frame relative to A's frame.</summary>
    public void SetDriveTarget(JointId joint, Vector3 position, Quaternion rotation)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (!TryGet(joint, out _, out Slot slot)) return;
        slot.TargetPosition = position;
        slot.TargetRotation = rotation;
        if (slot.IsDistance) return;
        JoltPhysics.SixDOFConstraint_SetTargetPositionCS(slot.Constraint, position.ToVec3());
        JoltPhysics.SixDOFConstraint_SetTargetOrientationCS(slot.Constraint, rotation.ToQuat());
        Wake(slot);
    }

    /// <summary>Drive velocity of B relative to A, in constraint space.</summary>
    public void SetDriveVelocity(JointId joint, Vector3 linear, Vector3 angular)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (!TryGet(joint, out _, out Slot slot)) return;
        slot.TargetLinearVelocity = linear;
        slot.TargetAngularVelocity = angular;
        if (slot.IsDistance) return;
        JoltPhysics.SixDOFConstraint_SetTargetVelocityCS(slot.Constraint, linear.ToVec3());
        JoltPhysics.SixDOFConstraint_SetTargetAngularVelocityCS(slot.Constraint, angular.ToVec3());
        Wake(slot);
    }

    /// <summary>Length of the total lambda (position plus motor, rotation plus motor) divided by the step length.</summary>
    public (float Force, float Torque) LoadOf(JointId joint, float stepSeconds)
    {
        if (disposed || !(stepSeconds > 0f) || !TryGet(joint, out _, out Slot slot)) return (0f, 0f);
        if (slot.IsDistance) return (DistanceJoint.LambdaLength(slot.Constraint) / stepSeconds, 0f);
        Vector3 force = JoltPhysics.SixDOFConstraint_GetTotalLambdaPosition(slot.Constraint).ToNumerics()
            + JoltPhysics.SixDOFConstraint_GetTotalLambdaMotorTranslation(slot.Constraint).ToNumerics();
        Vector3 torque = JoltPhysics.SixDOFConstraint_GetTotalLambdaRotation(slot.Constraint).ToNumerics()
            + JoltPhysics.SixDOFConstraint_GetTotalLambdaMotorRotation(slot.Constraint).ToNumerics();
        return (force.Length() / stepSeconds, torque.Length() / stepSeconds);
    }

    /// <summary>True only for a non-empty joint list, so a joined body keeps bit 2 clear.</summary>
    internal bool HasJoints(BodyId body) =>
        body.IsValid && jointsByBody.TryGetValue(body, out List<int> list) && list.Count > 0;

    /// <summary>
    /// True if a joint with BodiesCollide == false links the bodies. Safe to call from worker
    /// threads during a step: the pair set only changes between steps.
    /// </summary>
    public bool Connected(BodyId a, BodyId b) =>
        noCollidePairs.TryGetValue(Key(a.Value, b.Value), out int count) && count > 0;

    public void Dispose()
    {
        if (disposed) return;
        context.ThrowIfStepping();
        disposed = true;
        foreach (Slot slot in slots)
        {
            if (!slot.Alive) continue;
            RemoveNative(slot.Constraint);
            slot.Alive = false;
            slot.Constraint = IntPtr.Zero;
        }
        Count = 0;
        noCollidePairs.Clear();
        foreach (List<int> list in jointsByBody.Values) ReturnList(list);
        jointsByBody.Clear();
        removeScratch.Clear();
        if (worldBody.IsValid)
        {
            JoltPhysics.BodyInterface_RemoveBody(context.HitBodies, worldBody.Value);
            JoltPhysics.BodyInterface_DestroyBody(context.HitBodies, worldBody.Value);
            worldBody = BodyId.None;
        }
        if (worldShape != IntPtr.Zero)
        {
            JoltPhysics.Shape_Release(worldShape);
            worldShape = IntPtr.Zero;
        }
    }

    IntPtr CreateNative(in JointDesc desc)
    {
        if (desc.Distance.HasValue) return CreateDistanceNative(in desc);
        SixDOFConstraintSettings s;
        JoltPhysics.SixDOFConstraintSettings_Init(&s);
        s.Space = ConstraintSpace.LocalToBodyCom;
        s.SwingType = SwingType.Pyramid;
        // LocalToBodyCom: positions are relative to the centre of mass, in body axes.
        // The world side has no centre of mass, so its frame position stays in world space.
        s.Position1 = (desc.FrameA.Position - LocalCom(desc.BodyA)).ToRVec3();
        s.AxisX1 = Vector3.Transform(Vector3.UnitX, desc.FrameA.Rotation).ToVec3();
        s.AxisY1 = Vector3.Transform(Vector3.UnitY, desc.FrameA.Rotation).ToVec3();
        s.Position2 = (desc.FrameB.Position - LocalCom(desc.BodyB)).ToRVec3();
        s.AxisX2 = Vector3.Transform(Vector3.UnitX, desc.FrameB.Rotation).ToVec3();
        s.AxisY2 = Vector3.Transform(Vector3.UnitY, desc.FrameB.Rotation).ToVec3();

        JointAxisDesc axX = desc.X, axY = desc.Y, axZ = desc.Z;
        JointAxisDesc axTwist = desc.TwistX, axSwingY = desc.SwingY, axSwingZ = desc.SwingZ;
        ApplyAxis(&s, SixDOFConstraintAxis.TranslationX, in axX);
        ApplyAxis(&s, SixDOFConstraintAxis.TranslationY, in axY);
        ApplyAxis(&s, SixDOFConstraintAxis.TranslationZ, in axZ);
        ApplyAxis(&s, SixDOFConstraintAxis.RotationX, in axTwist);
        ApplyAxis(&s, SixDOFConstraintAxis.RotationY, in axSwingY);
        ApplyAxis(&s, SixDOFConstraintAxis.RotationZ, in axSwingZ);

        // Untouched, Jolt's limit springs have frequency 0, which means a hard limit.
        if (desc.LinearLimitSpring.Stiffness > 0f)
        {
            var spring = new SpringSettings { Mode = SpringMode.StiffnessAndDamping, FrequencyOrStiffness = desc.LinearLimitSpring.Stiffness, Damping = desc.LinearLimitSpring.Damping };
            s.LimitsSpringSettings_0 = s.LimitsSpringSettings_1 = s.LimitsSpringSettings_2 = spring;
        }

        JointDriveDesc dr0 = axX.Drive, dr1 = axY.Drive, dr2 = axZ.Drive;
        JointDriveDesc dr3 = axTwist.Drive, dr4 = axSwingY.Drive, dr5 = axSwingZ.Drive;
        var m0 = MotorFor(in dr0, rotation: false);
        var m1 = MotorFor(in dr1, rotation: false);
        var m2 = MotorFor(in dr2, rotation: false);
        var m3 = MotorFor(in dr3, rotation: true);
        var m4 = MotorFor(in dr4, rotation: true);
        var m5 = MotorFor(in dr5, rotation: true);
        s.MotorSettings_0 = m0;
        s.MotorSettings_1 = m1;
        s.MotorSettings_2 = m2;
        s.MotorSettings_3 = m3;
        s.MotorSettings_4 = m4;
        s.MotorSettings_5 = m5;

        // An invalid body id (BodyId.None, 0xFFFFFFFF) is fixed to the world, frame in world space.
        IntPtr constraint = JoltPhysics.SixDOFConstraint_Create(context.System, desc.BodyA.Value, desc.BodyB.Value, &s);
        if (constraint == IntPtr.Zero && (!desc.BodyA.IsValid || !desc.BodyB.IsValid))
        {
            // Fallback: one hidden static sphere at the origin. Its centre of mass is the origin,
            // so the settings above already hold the world-space frame.
            EnsureWorldBody();
            uint id1 = desc.BodyA.IsValid ? desc.BodyA.Value : worldBody.Value;
            uint id2 = desc.BodyB.IsValid ? desc.BodyB.Value : worldBody.Value;
            constraint = JoltPhysics.SixDOFConstraint_Create(context.System, id1, id2, &s);
        }
        if (constraint == IntPtr.Zero)
            throw new InvalidOperationException("Jolt refused the new joint.");
        ApplyMotorStates(constraint, in desc);
        JoltPhysics.PhysicsSystem_AddConstraint(context.System, constraint);
        return constraint;
    }

    IntPtr CreateDistanceNative(in JointDesc desc)
    {
        // LocalToBodyCom: points are relative to the centre of mass, as in CreateNative.
        Vector3 point1 = desc.FrameA.Position - LocalCom(desc.BodyA);
        Vector3 point2 = desc.FrameB.Position - LocalCom(desc.BodyB);
        // Points that coincide have no direction, and Jolt would freeze the bodies. Hang one point 1 mm lower.
        if ((WorldPoint(desc.BodyB, desc.FrameB.Position) - WorldPoint(desc.BodyA, desc.FrameA.Position)).LengthSquared() < 1e-8f)
        {
            if (desc.BodyB.IsValid) point2 += Down(desc.BodyB); else point1 += Down(desc.BodyA);
        }
        DistanceRange range = desc.Distance!.Value;
        IntPtr constraint = DistanceJoint.Create(context.System, desc.BodyA.Value, desc.BodyB.Value, point1, point2, range);
        if (constraint == IntPtr.Zero && (!desc.BodyA.IsValid || !desc.BodyB.IsValid))
        {
            // Same hidden world body as CreateNative: its centre of mass is the origin.
            EnsureWorldBody();
            uint id1 = desc.BodyA.IsValid ? desc.BodyA.Value : worldBody.Value;
            uint id2 = desc.BodyB.IsValid ? desc.BodyB.Value : worldBody.Value;
            constraint = DistanceJoint.Create(context.System, id1, id2, point1, point2, range);
        }
        if (constraint == IntPtr.Zero)
            throw new InvalidOperationException("Jolt refused the new joint.");
        JoltPhysics.PhysicsSystem_AddConstraint(context.System, constraint);
        return constraint;
    }

    static void ApplyAxis(SixDOFConstraintSettings* s, SixDOFConstraintAxis axis, in JointAxisDesc d)
    {
        switch (d.Mode)
        {
            case JointAxisMode.Free:
                JoltPhysics.SixDOFConstraintSettings_MakeFreeAxis(s, axis);
                break;
            case JointAxisMode.Locked:
                JoltPhysics.SixDOFConstraintSettings_MakeFixedAxis(s, axis);
                break;
            default:
                float min = d.Min, max = d.Max;
                if (axis == SixDOFConstraintAxis.RotationY || axis == SixDOFConstraintAxis.RotationZ)
                {
                    min = MathF.Max(min, -MathF.PI);
                    max = MathF.Min(max, MathF.PI);
                }
                JoltPhysics.SixDOFConstraintSettings_SetLimitedAxis(s, axis, min, max);
                break;
        }
    }

    static MotorSettings MotorFor(in JointDriveDesc drive, bool rotation)
    {
        // Axes without a drive get zero limits, so the shared rotation state cannot move them.
        float limit = drive.Mode == JointMotor.Off ? 0f : CapForce(drive.MaxForce);
        return new MotorSettings
        {
            SpringSettings = new SpringSettings
            {
                Mode = SpringMode.StiffnessAndDamping,
                FrequencyOrStiffness = drive.Stiffness,
                Damping = drive.Damping,
            },
            MinForceLimit = rotation ? 0f : -limit,
            MaxForceLimit = rotation ? 0f : limit,
            MinTorqueLimit = rotation ? -limit : 0f,
            MaxTorqueLimit = rotation ? limit : 0f,
        };
    }

    static float CapForce(float force)
    {
        if (!float.IsFinite(force) || force > 1e30f) return 1e30f;
        return force < 0f ? 0f : force;
    }

    static MotorState ToState(JointMotor mode) => mode switch
    {
        JointMotor.Velocity => MotorState.Velocity,
        JointMotor.Position => MotorState.Position,
        _ => MotorState.Off,
    };

    static void ApplyMotorStates(IntPtr constraint, in JointDesc desc)
    {
        JoltPhysics.SixDOFConstraint_SetMotorState(constraint, SixDOFConstraintAxis.TranslationX, ToState(desc.X.Drive.Mode));
        JoltPhysics.SixDOFConstraint_SetMotorState(constraint, SixDOFConstraintAxis.TranslationY, ToState(desc.Y.Drive.Mode));
        JoltPhysics.SixDOFConstraint_SetMotorState(constraint, SixDOFConstraintAxis.TranslationZ, ToState(desc.Z.Drive.Mode));
        // Jolt takes one state for all three rotation axes: use the highest of the three.
        MotorState rotation = MotorState.Off;
        rotation = MaxState(rotation, ToState(desc.TwistX.Drive.Mode));
        rotation = MaxState(rotation, ToState(desc.SwingY.Drive.Mode));
        rotation = MaxState(rotation, ToState(desc.SwingZ.Drive.Mode));
        JoltPhysics.SixDOFConstraint_SetMotorState(constraint, SixDOFConstraintAxis.RotationX, rotation);
        JoltPhysics.SixDOFConstraint_SetMotorState(constraint, SixDOFConstraintAxis.RotationY, rotation);
        JoltPhysics.SixDOFConstraint_SetMotorState(constraint, SixDOFConstraintAxis.RotationZ, rotation);
    }

    static MotorState MaxState(MotorState a, MotorState b) => (MotorState)Math.Max((int)a, (int)b);

    static void ApplyTargets(IntPtr constraint, Slot slot)
    {
        if (slot.IsDistance) return;
        JoltPhysics.SixDOFConstraint_SetTargetPositionCS(constraint, slot.TargetPosition.ToVec3());
        JoltPhysics.SixDOFConstraint_SetTargetOrientationCS(constraint, slot.TargetRotation.ToQuat());
        JoltPhysics.SixDOFConstraint_SetTargetVelocityCS(constraint, slot.TargetLinearVelocity.ToVec3());
        JoltPhysics.SixDOFConstraint_SetTargetAngularVelocityCS(constraint, slot.TargetAngularVelocity.ToVec3());
    }

    Vector3 LocalCom(BodyId body)
    {
        if (!body.IsValid) return Vector3.Zero;
        IntPtr shape = JoltPhysics.BodyInterface_GetShape(context.HitBodies, body.Value);
        return shape == IntPtr.Zero ? Vector3.Zero : JoltPhysics.Shape_GetCenterOfMass(shape).ToNumerics();
    }

    Vector3 WorldPoint(BodyId body, Vector3 framePosition)
    {
        if (!body.IsValid) return framePosition;
        Pose pose = bodies.GetPose(body);
        return pose.Position + Vector3.Transform(framePosition, pose.Rotation);
    }

    void EnsureWorldBody()
    {
        if (worldBody.IsValid) return;
        worldShape = JoltPhysics.SphereShape_Create(0.01f);
        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = worldShape;
        s.MotionType = MotionType.Static;
        s.ObjectLayer = LayerMatrix.ObjectLayer(0, false);
        s.IsSensor = 1;
        s.AllowDynamicOrKinematic = 1;
        uint raw = JoltPhysics.BodyInterface_CreateBody(context.HitBodies, &s);
        if (raw == 0xFFFFFFFF)
            throw new InvalidOperationException("Jolt refused the hidden world body for joints: the body limit is reached.");
        JoltPhysics.BodyInterface_AddBody(context.HitBodies, raw, Activation.DontActivate);
        worldBody = new BodyId(raw);
    }

    void RemoveNative(IntPtr constraint)
    {
        if (constraint == IntPtr.Zero) return;
        JoltPhysics.PhysicsSystem_RemoveConstraint(context.System, constraint);
        JoltPhysics.Constraint_Destroy(constraint);
    }

    bool TryGet(JointId joint, out int index, out Slot slot)
    {
        index = (int)(joint.Value & 0xFFFF);
        slot = null!;
        if (index >= slots.Count) return false;
        Slot candidate = slots[index];
        if (!candidate.Alive || candidate.Generation != (joint.Value >> 16)) return false;
        slot = candidate;
        return true;
    }

    void Retire(int index, Slot slot)
    {
        slot.Alive = false;
        slot.Constraint = IntPtr.Zero;
        slot.Generation = (slot.Generation + 1) & 0xFFFF;
        if (slot.Generation == 0) slot.Generation = 1;
        freeSlots.Push(index);
        Count--;
        RemoveFromIndex(slot.BodyA, index);
        if (slot.BodyB != slot.BodyA) RemoveFromIndex(slot.BodyB, index);
        slot.BodyA = BodyId.None;
        slot.BodyB = BodyId.None;
    }

    void AddToIndex(BodyId body, int index)
    {
        if (!body.IsValid) return;
        if (!jointsByBody.TryGetValue(body, out List<int> list))
        {
            list = TakeList();
            jointsByBody[body] = list;
        }
        list.Add(index);
        context.Colliders.Marks.Changed(body);
    }

    void RemoveFromIndex(BodyId body, int index)
    {
        if (!body.IsValid) return;
        if (!jointsByBody.TryGetValue(body, out List<int> list)) return;
        int at = list.IndexOf(index);
        if (at < 0) return;
        int lastAt = list.Count - 1;
        list[at] = list[lastAt];
        list.RemoveAt(lastAt);
        context.Colliders.Marks.Changed(body);
        if (list.Count == 0)
        {
            jointsByBody.Remove(body);
            ReturnList(list);
        }
    }

    List<int> TakeList()
    {
        int last = jointListPool.Count - 1;
        if (last < 0) return new List<int>();
        List<int> list = jointListPool[last];
        jointListPool.RemoveAt(last);
        return list;
    }

    void ReturnList(List<int> list)
    {
        list.Clear();
        if (jointListPool.Count < 64) jointListPool.Add(list);
    }

    void Wake(Slot slot)
    {
        WakeOne(slot.BodyA);
        WakeOne(slot.BodyB);
    }

    void WakeOne(BodyId body)
    {
        if (body.IsValid) bodies.Wake(body);
    }

    static ulong Key(uint x, uint y) => x < y ? ((ulong)x << 32) | y : ((ulong)y << 32) | x;

    void AddPair(BodyId a, BodyId b)
    {
        ulong key = Key(a.Value, b.Value);
        noCollidePairs[key] = noCollidePairs.TryGetValue(key, out int n) ? n + 1 : 1;
        PairChanged(a, b);
    }

    void RemovePair(BodyId a, BodyId b)
    {
        ulong key = Key(a.Value, b.Value);
        if (!noCollidePairs.TryGetValue(key, out int n)) return;
        if (n <= 1) noCollidePairs.Remove(key);
        else noCollidePairs[key] = n - 1;
        PairChanged(a, b);
    }

    /// <summary>1 mm down in the world, in the body's space.</summary>
    Vector3 Down(BodyId body) => Vector3.Transform(new Vector3(0f, -0.001f, 0f), Quaternion.Inverse(bodies.GetPose(body).Rotation));

    void PairChanged(BodyId a, BodyId b)
    {
        context.RulesChanged(a);
        context.RulesChanged(b);
    }
}
