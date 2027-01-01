using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Owns the one physics world and knows which component belongs to which body. Main thread only.</summary>
internal static class PhysicsRuntime
{
    static PhysicsWorld s_world;
    static float s_stepSeconds;

    static readonly List<AxlePhysics.Unity.Collider> s_colliders = new();
    static readonly List<AxlePhysics.Unity.Rigidbody> s_rigidbodies = new();
    static readonly Dictionary<AxlePhysics.Unity.Collider, int> s_colliderIndex = new();
    static readonly Dictionary<AxlePhysics.Unity.Rigidbody, int> s_rigidbodyIndex = new();
    static AxlePhysics.Unity.Collider[] s_colliderAt = new AxlePhysics.Unity.Collider[1024];
    static int s_colliderAtUsed;
    static BodyHost[] s_hostAt = new BodyHost[1024];
    static int s_hostAtUsed;
    static readonly List<BodyHost> s_dirty = new();
    static readonly List<AxlePhysics.Unity.Rigidbody> s_moveQueue = new();
    static readonly HashSet<AxlePhysics.Unity.Rigidbody> s_moveQueued = new();

    static readonly List<AxlePhysics.Unity.Collider> s_childColliders = new();
    static readonly List<AxlePhysics.Unity.Collider> s_rehomeBuffer = new();
    static readonly List<AxlePhysics.Unity.Rigidbody> s_moveBuffer = new();

    static readonly List<Joint> s_joints = new();
    static readonly List<Joint> s_jointDirty = new();
    static readonly List<Joint> s_jointBuffer = new();
    static readonly List<MonoBehaviour> s_breakTargets = new();
    static bool s_unpublished, s_saidFull;

    /// <summary>Created on first use.</summary>
    public static PhysicsWorld World
    {
        get
        {
            if (s_world != null) return s_world;
            // Jolt cannot grow these later. Room nobody uses is only reserved, not touched.
            var settings = new WorldSettings { MaxBodies = 262144, MaxBodyPairs = 262144, MaxContacts = 131072, TempBytes = 256 << 20, Gravity = Physics.gravity.ToCore() };
            var world = new PhysicsWorld(settings);
            Physics.ApplySettings(world);
            s_world = world;
            return world;
        }
    }
    public static bool Exists => s_world != null;
    /// <summary>True while collision and trigger messages are being sent.</summary>
    public static bool Dispatching { get; internal set; }

    public static void Register(AxlePhysics.Unity.Collider collider)
    {
        if (collider == null) return;
        if (s_colliderIndex.ContainsKey(collider)) return;
        s_colliderIndex[collider] = s_colliders.Count;
        s_colliders.Add(collider);
        if (Application.isPlaying) collider.Prewarm(); // in the Editor only when a query needs it
        Rehome(collider);
    }

    public static void Unregister(AxlePhysics.Unity.Collider collider)
    {
        if (collider == null) return;
        if (!RemoveRegistered(s_colliders, s_colliderIndex, collider)) return;
        BodyHost host = collider.Host;
        if (host == null) return;
        bool isStatic = host.Rigidbody == null;
        host.Remove(collider);
        if (isStatic && host.Colliders.Count == 0)
        {
            Dequeue(host);
            host.ReleaseBody();
        }
    }

    /// <summary>Moves the collider to the body it belongs to now: that of the nearest Rigidbody on it or above it, else its own.</summary>
    public static void Rehome(AxlePhysics.Unity.Collider collider)
    {
        if (collider == null) return;
        if (!s_colliderIndex.ContainsKey(collider)) return;
        BodyHost target = FindHostFor(collider) ?? new BodyHost(null, collider.transform);
        BodyHost old = collider.Host;
        if (ReferenceEquals(old, target)) return;
        old?.Remove(collider);
        target.Add(collider);
    }

    public static void Register(AxlePhysics.Unity.Rigidbody body)
    {
        if (body == null) return;
        if (s_rigidbodyIndex.ContainsKey(body)) return;
        s_rigidbodyIndex[body] = s_rigidbodies.Count;
        s_rigidbodies.Add(body);
        body.Host.Active = true;
        MarkDirty(body.Host);
        body.GetComponentsInChildren<AxlePhysics.Unity.Collider>(true, s_childColliders);
        for (int i = 0; i < s_childColliders.Count; i++)
        {
            AxlePhysics.Unity.Collider child = s_childColliders[i];
            if (s_colliderIndex.ContainsKey(child)) Rehome(child);
        }
        s_childColliders.Clear();
    }

    public static void Unregister(AxlePhysics.Unity.Rigidbody body)
    {
        if (body == null) return;
        if (!RemoveRegistered(s_rigidbodies, s_rigidbodyIndex, body)) return;
        BodyHost host = body.Host;
        host.Active = false;
        host.ReleaseBody();
        s_rehomeBuffer.Clear();
        s_rehomeBuffer.AddRange(host.Colliders);
        for (int i = 0; i < s_rehomeBuffer.Count; i++) Rehome(s_rehomeBuffer[i]);
        s_rehomeBuffer.Clear();
        if (host.Colliders.Count == 0) Dequeue(host);
    }

    /// <summary>Gives the collider an id if it has none yet.</summary>
    public static void AssignId(AxlePhysics.Unity.Collider collider)
    {
        if (collider == null || collider.Id.Value != 0) return;
        _ = collider.Entity; // cached now, so worker threads never ask Unity for it later
        SurfaceMaterial material = collider.m_Material != null ? collider.m_Material.ToCore() : SurfaceMaterial.Default;
        ColliderId id = World.Colliders.Allocate(material, collider.gameObject.layer, collider.m_IsTrigger);
        World.Colliders.SetModifiable(id, collider.m_HasModifiableContacts);
        collider.Id = id;
        StoreCollider(collider);
    }

    static void StoreCollider(AxlePhysics.Unity.Collider collider)
    {
        ColliderId id = collider.Id;
        if (id.Value == 0) return;
        int slot = (int)(id.Value & 0xFFFFF);
        if (slot >= s_colliderAt.Length) GrowColliders(slot + 1);
        s_colliderAt[slot] = collider;
        if (slot + 1 > s_colliderAtUsed) s_colliderAtUsed = slot + 1;
    }

    static void GrowColliders(int needed)
    {
        int capacity = s_colliderAt.Length;
        while (capacity < needed) capacity *= 2;
        Array.Resize(ref s_colliderAt, capacity);
    }

    static void GrowHosts(int needed)
    {
        int capacity = s_hostAt.Length;
        while (capacity < needed) capacity *= 2;
        Array.Resize(ref s_hostAt, capacity);
    }

    /// <summary>The collider is being destroyed: frees its id and its ignored pairs.</summary>
    public static void Forget(AxlePhysics.Unity.Collider collider)
    {
        if (collider is null) return;
        ColliderId id = collider.Id;
        if (id.Value == 0) return;
        if (Exists)
        {
            World.Ignored.Forget(id);
            World.Colliders.Release(id);
        }
        int slot = (int)(id.Value & 0xFFFFF);
        if (slot < s_colliderAtUsed && (uint)slot < (uint)s_colliderAt.Length && ReferenceEquals(s_colliderAt[slot], collider))
            s_colliderAt[slot] = null;
        collider.Id = default;
    }

    /// <summary>Calls body.ApplyMove right before the next step.</summary>
    public static void QueueMove(AxlePhysics.Unity.Rigidbody body)
    {
        if (body == null) return;
        if (s_moveQueued.Add(body)) s_moveQueue.Add(body);
    }

    /// <summary>Queues the host for the next flush.</summary>
    public static void MarkDirty(BodyHost host)
    {
        if (host == null) return;
        host.OnlyMoved = false;
        if (host.Queued) return;
        host.Queued = true;
        s_dirty.Add(host);
    }

    /// <summary>As MarkDirty, when nothing but the pose of child colliders changed.</summary>
    public static void MarkMoved(BodyHost host)
    {
        if (host.Queued) return;
        MarkDirty(host);
        host.OnlyMoved = true;
    }

    /// <summary>Called by BodyHost when its Jolt body appears or goes.</summary>
    public static void BodyChanged(BodyHost host, BodyId old)
    {
        if (old.IsValid)
        {
            int slot = (int)(old.Value & 0x7FFFFF);
            if (slot >= 0 && slot < s_hostAtUsed && ReferenceEquals(s_hostAt[slot], host))
                s_hostAt[slot] = null;
        }
        if (host.Body.IsValid)
        {
            int slot = (int)(host.Body.Value & 0x7FFFFF);
            if (slot >= s_hostAt.Length) GrowHosts(slot + 1);
            s_hostAt[slot] = host;
            if (slot + 1 > s_hostAtUsed) s_hostAtUsed = slot + 1;
        }
        if (host.Rigidbody is not null) MarkJointsOf(host.Rigidbody);
    }

    /// <summary>Joins the joint registry (once); disabled joints stay listed but never build a constraint.</summary>
    internal static void MarkJoint(Joint joint)
    {
        if (joint == null || joint.Registered) return;
        joint.Registered = true;
        s_joints.Add(joint);
    }

    internal static void UnmarkJoint(Joint joint)
    {
        if (joint == null || !joint.Registered) return;
        joint.Registered = false;
        s_joints.Remove(joint);
        if (joint.InDirtyList)
        {
            joint.InDirtyList = false;
            s_jointDirty.Remove(joint);
        }
    }

    /// <summary>Queues a joint for the next application; repeated calls collapse (no allocation).</summary>
    internal static void MarkJointDirty(Joint joint)
    {
        if (joint == null || joint.InDirtyList) return;
        joint.InDirtyList = true;
        s_jointDirty.Add(joint);
    }

    /// <summary>Marks the joints whose own or connected body is this one.</summary>
    static void MarkJointsOf(Rigidbody body)
    {
        for (int i = 0; i < s_joints.Count; i++)
        {
            Joint joint = s_joints[i];
            if (joint == null) continue;
            // By reference: a destroyed body equals null, and so would every joint to the world.
            if (ReferenceEquals(joint._body, body) || ReferenceEquals(joint.m_ConnectedBody, body))
            {
                joint.Id = JointId.None;
                joint.FramesReady = false;
                joint.FrameDirty = true;
                joint.BodyRebuilt();
            }
        }
    }

    /// <summary>Destroys the joint's constraint now (between steps); OnDisable calls this.</summary>
    internal static void DestroyJointNow(Joint joint)
    {
        if (joint == null || !joint.Id.IsValid || !Exists) return;
        JointId id = joint.Id;
        joint.Id = JointId.None;
        try { World.Joints.Destroy(id); } catch (Exception e) { Debug.LogException(e); }
    }

    /// <summary>Applies every queued joint change: creates, recreates or retargets constraints. After the hosts' flush, before a step.</summary>
    internal static void ApplyJoints()
    {
        if (s_jointDirty.Count == 0) return;
        s_jointBuffer.Clear();
        s_jointBuffer.AddRange(s_jointDirty);
        s_jointDirty.Clear();
        for (int i = 0; i < s_jointBuffer.Count; i++)
        {
            Joint joint = s_jointBuffer[i];
            joint.InDirtyList = false;
            if (joint == null) continue;
            if (!joint.EnabledNow)
            {
                DestroyJointNow(joint);
                continue;
            }
            try { ApplyJoint(joint); }
            catch (Exception e) { Debug.LogException(e); }
        }
        s_jointBuffer.Clear();
    }

    static void ApplyJoint(Joint joint)
    {
        Rigidbody own = joint.OwnBody;
        if (own == null)
        {
            DestroyJointNow(joint);
            return;
        }
        if (!own.Host.Body.IsValid)
        {
            joint.FrameDirty = true;
            joint.FramesReady = false;
        }
        BodyId bodyA = own.Host.Body;
        if (joint.HadConnectedBody && joint.m_ConnectedBody == null)
        {
            DestroyJointNow(joint);
            return;
        }
        Rigidbody connected = joint.m_ConnectedBody;
        BodyId bodyB = BodyId.None;
        Pose? poseB = null;
        if (connected != null)
        {
            bodyB = connected.Host.Body;
            if (!bodyB.IsValid)
            {
                DestroyJointNow(joint);
                return;
            }
            poseB = World.Bodies.GetPose(bodyB);
        }
        if (!bodyA.IsValid)
        {
            DestroyJointNow(joint);
            return;
        }
        Pose poseA = World.Bodies.GetPose(bodyA);

        if (joint.FrameDirty || !joint.FramesReady)
        {
            joint.FrameA = new Pose(joint.AnchorLocal(), joint.OwnFrameRotation().ToCore());
            joint.FrameB = joint.ComputeFrameB(joint.FrameA, poseA, poseB);
            joint.FramesReady = true;
            joint.FrameDirty = joint.TargetDirty = joint.SettingsDirty = false;
            joint.HadConnectedBody = connected != null;
            JointDesc desc = joint.BuildDesc(bodyA, bodyB);
            if (joint.Id.IsValid)
            {
                World.Joints.Destroy(joint.Id);
                joint.Id = JointId.None;
            }
            joint.Id = World.Joints.Create(in desc);
            ApplyTargets(joint);
            return;
        }

        bool settings = joint.SettingsDirty;
        joint.SettingsDirty = joint.TargetDirty = false;
        if (!settings && joint.Id.IsValid)
        {
            ApplyTargets(joint);
            return;
        }

        // Limits, drives or collision changed: rebuild the constraint with the same frames.
        JointDesc rebuild = joint.BuildDesc(bodyA, bodyB);
        if (joint.Id.IsValid)
        {
            World.Joints.Destroy(joint.Id);
            joint.Id = JointId.None;
        }
        joint.Id = World.Joints.Create(in rebuild);
        ApplyTargets(joint);
    }

    static void ApplyTargets(Joint joint)
    {
        if (!joint.Id.IsValid) return;
        var (position, rotation, velocity, angular) = joint.DriveTarget();
        World.Joints.SetDriveTarget(joint.Id, position, rotation);
        World.Joints.SetDriveVelocity(joint.Id, velocity, angular);
    }

    /// <summary>Breaking: joints over their finite breakForce or breakTorque send OnJointBreak(float) once, then are destroyed.</summary>
    internal static void CheckBreaks(float seconds)
    {
        if (!Exists || !(seconds > 0f)) return;
        s_jointBuffer.Clear();
        foreach (Joint candidate in s_joints)
            if (candidate is not null && (float.IsFinite(candidate.m_BreakForce) || float.IsFinite(candidate.m_BreakTorque))) s_jointBuffer.Add(candidate);
        try
        {
        for (int i = 0; i < s_jointBuffer.Count; i++)
        {
            Joint joint = s_jointBuffer[i];
            if (joint == null || !joint.Id.IsValid) continue;
            float breakForce = joint.m_BreakForce;
            float breakTorque = joint.m_BreakTorque;
            if (!float.IsFinite(breakForce) && !float.IsFinite(breakTorque)) continue;
            (float force, float torque) = World.Joints.LoadOf(joint.Id, seconds);
            bool over = (float.IsFinite(breakForce) && force > breakForce) || (float.IsFinite(breakTorque) && torque > breakTorque);
            if (!over) continue;
            SendJointBreak(joint, float.IsFinite(breakForce) && force > breakForce ? force : torque);
            DestroyJointNow(joint);
            UnityEngine.Object.Destroy(joint);
            if (joint.InDirtyList)
            {
                joint.InDirtyList = false;
                s_jointDirty.Remove(joint);
            }
        }
        }
        finally { s_jointBuffer.Clear(); }
    }

    /// <summary>Sends OnJointBreak(float) to every script on the joint's GameObject, like the other messages.</summary>
    static void SendJointBreak(Joint joint, float breakForce)
    {
        joint.gameObject.GetComponents(s_breakTargets);
        for (int i = 0; i < s_breakTargets.Count; i++) MessageHandlers.SendJointBreak(s_breakTargets[i], breakForce);
        s_breakTargets.Clear();
    }

    /// <summary>Null for unknown or released ids.</summary>
    public static AxlePhysics.Unity.Collider Find(ColliderId id)
    {
        AxlePhysics.Unity.Collider collider = FindAnyThread(id);
        return collider != null ? collider : null;
    }

    /// <summary>As Find, without asking Unity whether the component still exists, so worker threads can call it.</summary>
    internal static AxlePhysics.Unity.Collider FindAnyThread(ColliderId id)
    {
        if (id.Value == 0) return null;
        int slot = (int)(id.Value & 0xFFFFF);
        if (slot >= s_colliderAtUsed || slot >= s_colliderAt.Length) return null;
        AxlePhysics.Unity.Collider collider = s_colliderAt[slot];
        return collider is not null && collider.Id == id ? collider : null;
    }

    public static BodyHost Find(BodyId id)
    {
        if (!id.IsValid) return null;
        int slot = (int)(id.Value & 0x7FFFFF);
        if (slot >= s_hostAtUsed || slot >= s_hostAt.Length) return null;
        BodyHost host = s_hostAt[slot];
        return host is not null && host.Body == id ? host : null;
    }

    /// <summary>A rule changed that may concern any pair, so no body may go on with the contacts of its last step.</summary>
    public static void AllRulesChanged()
    {
        for (int i = 0; i < s_hostAtUsed; i++)
        {
            BodyHost host = s_hostAt[i];
            if (host is not null) s_world.Context.RulesChanged(host.Body);
        }
    }

    /// <summary>Applies queued changes. Every query and every state read calls it; it costs nothing when the queue is empty.</summary>
    public static void PrepareQuery()
    {
        while (s_dirty.Count > 0)
        {
            int last = s_dirty.Count - 1;
            BodyHost host = s_dirty[last];
            s_dirty.RemoveAt(last);
            host.Queued = false;
            try { host.Flush(); }
            catch (Exception e) { Debug.LogException(e); }
        }
    }

    /// <summary>PrepareQuery plus moved transforms.</summary>
    public static void SyncTransforms()
    {
        PrepareQuery();
        PoseSync.Pull();
        PrepareQuery();
    }

    /// <summary>One simulation step with everything around it, then messages.</summary>
    public static void Step(float seconds)
    {
        ThrowIfDispatching();
        SyncTransforms();
        Run(seconds);
        Publish();
    }

    /// <summary>Whether nothing is registered that a step could move or touch.</summary>
    public static bool IsEmpty => s_colliders.Count == 0 && s_rigidbodies.Count == 0;

    public static void ThrowIfDispatching()
    {
        if (Dispatching)
            throw new InvalidOperationException("Physics.Simulate cannot be called from a collision or trigger callback.");
    }

    /// <summary>Advances the world. Nobody sees the result until Publish.</summary>
    public static void Run(float seconds)
    {
        s_stepSeconds = seconds;
        ApplyQueuedMoves(seconds);
        WheelSimulation.Step(seconds);
        ApplyJoints();
        ContactModification.BeforeStep(World);
        World.Step(seconds);
        if (World.Context.OutOfRoom is { } what && !s_saidFull)
        {
            s_saidFull = true;
            Debug.LogWarning($"AxlePhysics: more touching objects than there is room for ({what}), so some of them pass through each other.");
        }
        s_unpublished = true;
        if (World.TakeEditorError() is { } error) Debug.LogException(error);
    }

    /// <summary>Hands the last step's poses to the Transforms and sends its messages, once.</summary>
    public static void Publish()
    {
        if (!s_unpublished || !Exists) return;
        s_unpublished = false;
        PoseSync.Push();
        Dispatching = true;
        try
        {
            CheckBreaks(s_stepSeconds);
            ContactEvents.Send(World);
            if (Physics.invokeCollisionCallbacks) ContactListeners.AskSome(World, s_colliders);
            MessageDispatcher.Dispatch(World);
        }
        finally { Dispatching = false; }
    }

    /// <summary>Length of the current or last step; Time.fixedDeltaTime before the first.</summary>
    public static float StepSeconds => s_stepSeconds > 0f ? s_stepSeconds : Time.fixedDeltaTime;

    /// <summary>Destroys the native world. Components stay registered, so the next use builds a fresh world from them.</summary>
    public static void Shutdown()
    {
        PoseSync.Clear();
        WheelSimulation.Clear();
        MeshCooking.Clear();
        TerrainCooking.Clear();
        MeshReadCache.Clear();
        s_unpublished = s_saidFull = false;
        AxlePhysics.Unity.Collider.ReleaseAllShapes();
        BodyHost.ReleasePlaceholder();
        PhysicsWorld world = s_world;
        if (world != null)
        {
            s_world = null;
            world.Dispose();
        }
        ContactModification.Shutdown();
        ContactEvents.Shutdown();
        for (int i = 0; i < s_colliderAtUsed; i++)
        {
            AxlePhysics.Unity.Collider known = s_colliderAt[i];
            if (known is not null) known.Id = default; // also disabled ones
            s_colliderAt[i] = null;
        }
        s_colliderAtUsed = 0;
        for (int i = 0; i < s_hostAtUsed; i++) s_hostAt[i] = null;
        s_hostAtUsed = 0;
        s_moveQueue.Clear();
        s_moveQueued.Clear();
        for (int i = 0; i < s_joints.Count; i++)
        {
            Joint joint = s_joints[i];
            joint.Id = JointId.None;
            joint.FrameDirty = true;
            joint.TargetDirty = false;
            joint.InDirtyList = false;
        }
        s_jointDirty.Clear();
        for (int i = 0; i < s_colliders.Count; i++)
        {
            AxlePhysics.Unity.Collider collider = s_colliders[i];
            BodyHost host = collider.Host;
            if (host == null) continue;
            host.Body = BodyId.None;
            host.PoseSlot = -1;
            MarkDirty(host);
        }
        for (int i = 0; i < s_rigidbodies.Count; i++)
        {
            BodyHost host = s_rigidbodies[i].Host;
            host.Body = BodyId.None;
            host.PoseSlot = -1;
            MarkDirty(host);
        }
    }

    static BodyHost FindHostFor(AxlePhysics.Unity.Collider collider)
    {
        AxlePhysics.Unity.Rigidbody body = collider.GetComponentInParent<AxlePhysics.Unity.Rigidbody>(true);
        while (body != null && !s_rigidbodyIndex.ContainsKey(body))
        {
            Transform parent = body.transform.parent;
            body = parent != null ? parent.GetComponentInParent<AxlePhysics.Unity.Rigidbody>(true) : null;
        }
        return body != null ? body.Host : null;
    }

    static void ApplyQueuedMoves(float seconds)
    {
        if (s_moveQueue.Count == 0) return;
        s_moveBuffer.Clear();
        s_moveBuffer.AddRange(s_moveQueue);
        s_moveQueue.Clear();
        s_moveQueued.Clear();
        for (int i = 0; i < s_moveBuffer.Count; i++)
        {
            AxlePhysics.Unity.Rigidbody body = s_moveBuffer[i];
            if (body == null) continue;
            if (!body.Host.Body.IsValid) continue;
            body.ApplyMove(seconds);
        }
        s_moveBuffer.Clear();
    }

    static void Dequeue(BodyHost host)
    {
        if (!host.Queued) return;
        host.Queued = false;
        s_dirty.Remove(host);
    }

    static bool RemoveRegistered<T>(List<T> list, Dictionary<T, int> index, T item) where T : Component
    {
        if (!index.TryGetValue(item, out int i)) return false;
        index.Remove(item);
        int last = list.Count - 1;
        if (i != last)
        {
            T moved = list[last];
            list[i] = moved;
            index[moved] = i;
        }
        list.RemoveAt(last);
        return true;
    }
}
