using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Settings for one new body.</summary>
public struct BodyDesc
{
    public IntPtr Shape;
    public BodyKind Kind;
    public Pose Pose;
    public int Layer;
    public bool Sensor;
    public bool FastMoving;
    public Vector3 Velocity, AngularVelocity;
    public float GravityFactor, Friction, Bounce;
    public bool AllowSleep;

    /// <summary>Identity pose, gravity 1, friction 0.6, sleeping allowed.</summary>
    public static BodyDesc Default => new()
    {
        Shape = IntPtr.Zero,
        Kind = BodyKind.Dynamic,
        Pose = new Pose(Vector3.Zero, Quaternion.Identity),
        Layer = 0,
        Sensor = false,
        FastMoving = false,
        Velocity = Vector3.Zero,
        AngularVelocity = Vector3.Zero,
        GravityFactor = 1f,
        Friction = 0.6f,
        Bounce = 0f,
        AllowSleep = true,
    };
}

/// <summary>Creates, moves and destroys the bodies of one world and tracks which collider each body belongs to.</summary>
public sealed unsafe class BodyStore : IDisposable
{
    readonly WorldContext context;
    // Layer each body was created with, by Jolt body index. SetLayer and SetKind rewrite the object layer from it.
    readonly int[] layers;
    readonly bool[] meetsNonDynamic;
    // Bodies still alive, for Dispose. Entries go stale once a body id is reused, so Dispose re-checks liveness first.
    readonly List<BodyId> bodies = new();
    // Position of each live body's full id in <see cref="bodies"/>, by body index; -1 when the slot holds no live body.
    // Destroy swaps the last entry into the gap instead of scanning the list.
    readonly int[] bodyPositions;
    // Kinematic bodies moved for the coming step, and those moved in the last step (see BeginStep).
    readonly List<BodyId> movedNext = new(), movedLast = new();
    // Step stamp per body index: the step in which the body was last moved.
    readonly int[] movedStamp;
    // Jolt gives tree nodes back only while stepping. Without steps (paused, loading) every added body keeps its own
    // until none are left, and then Jolt ends the process. So the tree is tidied after this many.
    readonly int tidyEvery;
    int addedSinceStep;
    int addedSinceTidy;
    int stepCount;
    bool disposed;

    public BodyStore(WorldContext context)
    {
        this.context = context ?? throw new ArgumentNullException(nameof(context));
        layers = new int[context.Settings.MaxBodies];
        meetsNonDynamic = new bool[context.Settings.MaxBodies];
        bodyPositions = new int[context.Settings.MaxBodies];
        Array.Fill(bodyPositions, -1);
        movedStamp = new int[context.Settings.MaxBodies];
        tidyEvery = Math.Max(64, context.Settings.MaxBodies / 8);
    }

    public int Count { get; private set; }

    static MotionType ToMotionType(BodyKind kind) => kind switch
    {
        BodyKind.Static => MotionType.Static,
        BodyKind.Kinematic => MotionType.Kinematic,
        _ => MotionType.Dynamic,
    };

    static BodyKind ToBodyKind(MotionType type) => type switch
    {
        MotionType.Static => BodyKind.Static,
        MotionType.Kinematic => BodyKind.Kinematic,
        _ => BodyKind.Dynamic,
    };

    public BodyId Create(in BodyDesc desc, IntPtr compound, ColliderId[] colliders)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);

        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = desc.Shape;
        s.Position = desc.Pose.Position.ToRVec3();
        s.Rotation = desc.Pose.Rotation.ToQuat();
        s.LinearVelocity = desc.Velocity.ToVec3();
        s.AngularVelocity = desc.AngularVelocity.ToVec3();
        s.ObjectLayer = LayerMatrix.ObjectLayer(desc.Layer, desc.Kind != BodyKind.Static);
        s.MotionType = ToMotionType(desc.Kind);
        s.AllowDynamicOrKinematic = 1;
        s.IsSensor = desc.Sensor ? 1 : 0;
        if (desc.Sensor) s.CollideKinematicVsNonDynamic = 1;
        if (colliders != null && colliders.Length > 1) s.UseManifoldReduction = 0;
        s.MotionQuality = desc.FastMoving ? MotionQuality.LinearCast : MotionQuality.Discrete;
        s.Friction = desc.Friction;
        s.Restitution = desc.Bounce;
        s.LinearDamping = 0f;
        s.AngularDamping = 0f;
        s.MaxAngularVelocity = 50f;
        s.GravityFactor = desc.GravityFactor;
        s.AllowSleeping = desc.AllowSleep ? 1 : 0;

        uint raw = JoltPhysics.BodyInterface_CreateBody(context.HitBodies, &s);
        if (raw == 0xFFFFFFFF)
            throw new InvalidOperationException("Jolt refused the new body: the body limit is reached.");
        var body = new BodyId(raw);

        JoltPhysics.BodyInterface_AddBody(context.HitBodies, raw,
            desc.Kind == BodyKind.Static ? Activation.DontActivate : Activation.Activate);
        addedSinceTidy++;
        if (++addedSinceStep >= tidyEvery) Tidy();

        layers[body.Index] = desc.Layer;
        meetsNonDynamic[body.Index] = false;
        bodyPositions[body.Index] = bodies.Count;
        bodies.Add(body);
        Count++;

        if (colliders != null)
            context.Colliders.Set(body, compound, colliders);
        return body;
    }

    public void Destroy(BodyId body)
    {
        context.ThrowIfStepping();
        if (!body.IsValid || disposed) return;
        // Unknown or already destroyed id: the tracked full id for this slot must match exactly.
        int position = bodyPositions[body.Index];
        if (position < 0 || bodies[position] != body) return;

        WakeNeighbours(body);
        JoltPhysics.BodyInterface_RemoveBody(context.HitBodies, body.Value);
        JoltPhysics.BodyInterface_DestroyBody(context.HitBodies, body.Value);
        context.Colliders.Remove(body);
        layers[body.Index] = 0;
        bodyPositions[body.Index] = -1;
        int last = bodies.Count - 1;
        if (position != last)
        {
            BodyId moved = bodies[last];
            bodies[position] = moved;
            bodyPositions[moved.Index] = position;
        }
        bodies.RemoveAt(last);
        Count--;
    }

    /// <summary>Wakes everything around the body. Jolt leaves neighbours asleep, in mid-air, when their support is moved, reshaped or removed.</summary>
    internal void WakeNeighbours(BodyId body)
    {
        IntPtr shape = JoltPhysics.BodyInterface_GetShape(context.HitBodies, body.Value);
        if (shape == IntPtr.Zero) return;
        (Vector3 min, Vector3 max) = ShapeTools.Bounds(shape, GetPose(body));
        var margin = new Vector3(0.05f);
        JoltPhysics.BodyInterface_ActivateBodiesInAABox(context.HitBodies, (min - margin).ToVec3(), (max + margin).ToVec3());
    }

    public Pose GetPose(BodyId body)
    {
        RVec3 p;
        Quat q;
        JoltPhysics.BodyInterface_GetPositionAndRotation(context.HitBodies, body.Value, &p, &q);
        return new Pose(p.ToNumerics(), q.ToNumerics());
    }

    /// <summary>Replaces shape and colliders; pose, velocities, mass and inertia stay. The caller keeps its own shape reference.</summary>
    public void SetShape(BodyId body, IntPtr shape, IntPtr compound, ColliderId[] colliders, bool wake = true)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        if (wake) WakeNeighbours(body);
        JoltPhysics.BodyInterface_SetShape(context.HitBodies, body.Value, shape, false,
            wake ? Activation.Activate : Activation.DontActivate);
        if (colliders != null && colliders.Length > 1)
        {
            IntPtr lockPtr = JoltPhysics.BodyLockInterface_LockWrite(context.HitLocks, body.Value);
            try
            {
                IntPtr lockedBody = JoltPhysics.BodyLockWrite_GetBody(lockPtr);
                if (lockedBody != IntPtr.Zero)
                    JoltPhysics.Body_SetUseManifoldReduction(lockedBody, 0);
            }
            finally { JoltPhysics.BodyLockInterface_UnlockWrite(context.HitLocks, lockPtr); }
        }
        else
        {
            // Single collider again: manifold reduction may resume.
            JoltPhysics.BodyInterface_SetUseManifoldReduction(context.HitBodies, body.Value, 1);
        }
        if (colliders != null)
            context.Colliders.Set(body, compound, colliders);
    }

    /// <summary>A sensor touches nothing; for a body that has no colliders for the moment.</summary>
    public void SetSensor(BodyId body, bool on)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        JoltPhysics.BodyInterface_SetIsSensor(context.HitBodies, body.Value, on ? 1 : 0);
    }

    /// <summary>Whether the body also meets static and kinematic bodies, which a kinematic body with a trigger needs.</summary>
    public void SetMeetsNonDynamic(BodyId body, bool on)
    {
        context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(disposed, this);
        IntPtr lockPtr = JoltPhysics.BodyLockInterface_LockWrite(context.HitLocks, body.Value);
        try
        {
            IntPtr lockedBody = JoltPhysics.BodyLockWrite_GetBody(lockPtr);
            if (lockedBody == IntPtr.Zero) return;
            int want = on ? 1 : 0;
            if (JoltPhysics.Body_GetCollideKinematicVsNonDynamic(lockedBody) == want) return;
            JoltPhysics.Body_SetCollideKinematicVsNonDynamic(lockedBody, want);
            meetsNonDynamic[body.Index] = on;
            context.Colliders.Marks.Changed(body);
        }
        finally { JoltPhysics.BodyLockInterface_UnlockWrite(context.HitLocks, lockPtr); }
    }

    public void SetPose(BodyId body, Pose pose, bool wake = true)
    {
        context.ThrowIfStepping();
        if (wake) WakeNeighbours(body);
        JoltPhysics.BodyInterface_SetPositionAndRotation(context.HitBodies, body.Value,
            pose.Position.ToRVec3(), pose.Rotation.ToQuat(),
            wake ? Activation.Activate : Activation.DontActivate);
    }

    public Vector3 GetVelocity(BodyId body) =>
        JoltPhysics.BodyInterface_GetLinearVelocity(context.HitBodies, body.Value).ToNumerics();

    public void SetVelocity(BodyId body, Vector3 v)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_SetLinearVelocity(context.HitBodies, body.Value, v.ToVec3());
    }

    public Vector3 GetAngularVelocity(BodyId body) =>
        JoltPhysics.BodyInterface_GetAngularVelocity(context.HitBodies, body.Value).ToNumerics();

    public void SetAngularVelocity(BodyId body, Vector3 v)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_SetAngularVelocity(context.HitBodies, body.Value, v.ToVec3());
    }

    public Vector3 GetPointVelocity(BodyId body, Vector3 worldPoint) =>
        JoltPhysics.BodyInterface_GetPointVelocity(context.HitBodies, body.Value, worldPoint.ToRVec3()).ToNumerics();

    public void MoveKinematic(BodyId body, Pose target, float seconds)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_MoveKinematic(context.HitBodies, body.Value,
            target.Position.ToRVec3(), target.Rotation.ToQuat(), seconds);
        if (movedStamp[body.Index] != stepCount + 1)
        {
            movedStamp[body.Index] = stepCount + 1;
            movedNext.Add(body);
        }
    }

    void Tidy()
    {
        addedSinceStep = addedSinceTidy = 0;
        JoltPhysics.PhysicsSystem_OptimizeBroadPhase(context.System);
    }

    /// <summary>
    /// Call right before each step. Jolt keeps a kinematic body moving after MoveKinematic
    /// (it only sets a velocity), so every body moved in the previous step and not moved
    /// again since gets zero velocity and stays at its target.
    /// </summary>
    public void BeginStep()
    {
        context.ThrowIfStepping();
        // Bodies added one by one make a tree that every query searches about a third longer. Rebuilding waits for
        // an eighth of all bodies to be new, so a steady stream of bullets does not pay for it in each step.
        if (addedSinceTidy >= Math.Max(128, bodies.Count / 8)) Tidy();
        addedSinceStep = 0;
        foreach (BodyId body in movedLast)
        {
            if (movedStamp[body.Index] == stepCount + 1) continue;
            int position = bodyPositions[body.Index];
            if (position < 0 || bodies[position] != body) continue; // gone, or the slot now holds a newer body
            if (JoltPhysics.BodyInterface_GetMotionType(context.HitBodies, body.Value) != MotionType.Kinematic) continue;
            JoltPhysics.BodyInterface_SetLinearAndAngularVelocity(context.HitBodies, body.Value, default, default);
        }
        movedLast.Clear();
        movedLast.AddRange(movedNext);
        movedNext.Clear();
        stepCount++;
    }

    public void SetKind(BodyId body, BodyKind kind)
    {
        context.ThrowIfStepping();
        MotionType motion = ToMotionType(kind);
        if (JoltPhysics.BodyInterface_GetMotionType(context.HitBodies, body.Value) == motion) return;
        JoltPhysics.BodyInterface_SetMotionType(context.HitBodies, body.Value, motion, Activation.Activate);
        if (kind == BodyKind.Kinematic)
        {
            // Jolt keeps linear velocity across a motion-type change; a kinematic body must not carry one over.
            JoltPhysics.BodyInterface_SetLinearAndAngularVelocity(context.HitBodies, body.Value, default, default);
        }
        JoltPhysics.BodyInterface_SetObjectLayer(context.HitBodies, body.Value,
            LayerMatrix.ObjectLayer(layers[body.Index], kind != BodyKind.Static));
    }

    /// <summary>The layer Jolt filters this body by; <see cref="LayerMatrix.PerCollider"/> when its colliders decide.</summary>
    public int LayerOf(BodyId body) => layers[body.Index];

    /// <summary>Jolt then makes pairs that only our filter turns away.</summary>
    internal bool MeetsNonDynamic(BodyId body) => meetsNonDynamic[body.Index];

    public void SetLayer(BodyId body, int layer)
    {
        context.ThrowIfStepping();
        if (layers[body.Index] == layer) return;
        layers[body.Index] = layer;
        BodyKind kind = ToBodyKind(JoltPhysics.BodyInterface_GetMotionType(context.HitBodies, body.Value));
        JoltPhysics.BodyInterface_SetObjectLayer(context.HitBodies, body.Value,
            LayerMatrix.ObjectLayer(layer, kind != BodyKind.Static));
        context.Colliders.Marks.Changed(body);
    }

    /// <summary>Swept collision detection, so a fast body does not pass through thin ones.</summary>
    public void SetFastMoving(BodyId body, bool on)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_SetMotionQuality(context.HitBodies, body.Value, on ? MotionQuality.LinearCast : MotionQuality.Discrete);
    }

    public void SetMaxLinearVelocity(BodyId body, float metersPerSecond)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_SetMaxLinearVelocity(context.HitBodies, body.Value, metersPerSecond);
    }

    public bool IsAwake(BodyId body) =>
        JoltPhysics.BodyInterface_IsActive(context.HitBodies, body.Value);

    public void Wake(BodyId body)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_ActivateBody(context.HitBodies, body.Value);
    }

    public void Sleep(BodyId body)
    {
        context.ThrowIfStepping();
        JoltPhysics.BodyInterface_DeactivateBody(context.HitBodies, body.Value);
    }

    public void Dispose()
    {
        if (disposed) return;
        disposed = true;
        foreach (BodyId body in bodies)
        {
            JoltPhysics.BodyInterface_RemoveBody(context.HitBodies, body.Value);
            JoltPhysics.BodyInterface_DestroyBody(context.HitBodies, body.Value);
            context.Colliders.Remove(body);
        }
        bodies.Clear();
        Count = 0;
    }
}
