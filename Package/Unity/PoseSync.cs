using System;
using System.Collections.Generic;
using System.Threading;
using Unity.Collections;
using Unity.Jobs;
using UnityEngine;
using UnityEngine.Jobs;
namespace AxlePhysics.Unity;

/// <summary>Moves poses between Transforms and the physics world. Main thread only.</summary>
internal static class PoseSync
{
    const float PositionEpsilon = 1e-5f;
    /// <summary>Allowed difference between two unit quaternions, about 0.001 degrees. Above the rounding noise of a turning parent.</summary>
    const float RotationEpsilon = 1e-5f;
    const float ScaleRelativeEpsilon = 2e-4f;

    struct Slot
    {
        public BodyHost Host;
        public Collider Child; // null for a root
        public Transform Transform;
        public Transform Parent; // seen parent at last track/pull; a different one makes Depth stale
        public Vector3 Position, Scale;
        public Quaternion Rotation;
        public bool Waiting; // a Teleported pose waits for the next Push
    }

    struct Reading
    {
        public Vector3 Position;
        public Quaternion Rotation;
        public Vector3 Scale;
        public Vector3 LocalPosition;
        public byte Valid;
    }

    struct Written
    {
        public Vector3 Position;
        public Quaternion Rotation;
        public byte Use;
    }

    struct WriteJob : IJobParallelForTransform
    {
        public NativeArray<Written> Poses;

        public void Execute(int index, TransformAccess transform)
        {
            Written w = Poses[index];
            if (w.Use == 0) return;
            if (transform.isValid) transform.SetPositionAndRotation(w.Position, w.Rotation);
            w.Use = 0;
            Poses[index] = w;
        }
    }

    struct ReadJob : IJobParallelForTransform
    {
        [WriteOnly] public NativeArray<Reading> Readings;

        public void Execute(int index, TransformAccess transform)
        {
            if (!transform.isValid) { Readings[index] = default; return; }
            Vector3 p; Quaternion q;
            transform.GetPositionAndRotation(out p, out q);
            Matrix4x4 m = transform.localToWorldMatrix;
            Vector3 scale = ScaleOf(in m, q);
            Readings[index] = new Reading { Position = p, Rotation = q, Scale = scale, LocalPosition = transform.localPosition, Valid = 1 };
        }
    }

    static Slot[] s_slots;
    static int s_count;
    static int s_staticIndex;
    static TransformAccessArray s_transforms;
    static NativeArray<Reading> s_readings;
    static NativeArray<Written> s_written;
    static int s_depthCheckIndex;

    static readonly List<(BodyHost Host, Pose Pose)> s_writeList = new();
    static readonly List<(BodyHost Host, Pose Pose)> s_writeSorted = new();
    static readonly List<int> s_depthCounts = new();
    static readonly List<BodyHost> s_waiting = new();
    internal static int s_writePasses;

    const int ManyBodies = 512;
    /// <summary>Slots whose layer is read per step. Each read is a call into Unity; with more slots than this it goes round.</summary>
    const int LayersPerStep = 2048;
    static readonly ParallelRanges s_ranges = new();
    static readonly Action<int, int> s_fill = Fill;
    static unsafe Written* s_writtenAt;
    static ActivePoses s_active;
    static int[] s_below = new int[ManyBodies];
    static int s_belowCount, s_layerIndex;

    public static void Track(BodyHost host)
    {
        if (host is null || host.Transform == null) return;

        EnsureSlots(s_count + 1);
        if (host.PoseSlot < 0)
        {
            host.Transform.GetPositionAndRotation(out Vector3 p, out Quaternion q);
            ref Slot slot = ref AddSlot(host.Transform);
            slot.Host = host;
            slot.Position = p;
            slot.Rotation = q;
            slot.Scale = ScaleOf(host.Transform);
            host.PoseSlot = s_count - 1;
        }
        // Depth: Rigidbodies above this Transform; parents write before children.
        host.Depth = host.Rigidbody is null ? 0 : CountRigidbodiesAbove(host.Transform);
        s_slots[host.PoseSlot].Parent = host.Transform.parent;

        // Children on other GameObjects, relative to the root Transform as it is now.
        host.Transform.GetPositionAndRotation(out Vector3 rootPos, out Quaternion rootRot);
        Quaternion invRoot = rootRot.Inverted();
        for (int i = 0; i < host.Colliders.Count; i++)
        {
            Collider child = host.Colliders[i];
            if (child == null || child.transform == host.Transform) continue;
            child.transform.GetPositionAndRotation(out Vector3 p, out Quaternion q);
            Vector3 relPos = invRoot * (p - rootPos);
            Quaternion relRot = invRoot * q;
            Vector3 scale = ScaleOf(child.transform);
            if (child.PoseSlot < 0)
            {
                EnsureSlots(s_count + 1);
                ref Slot slot = ref AddSlot(child.transform);
                slot.Host = host;
                slot.Child = child;
                slot.Parent = child.transform.parent;
                slot.Position = relPos;
                slot.Rotation = relRot;
                slot.Scale = scale;
                child.PoseSlot = s_count - 1;
            }
            else
            {
                ref Slot slot = ref s_slots[child.PoseSlot];
                slot.Parent = child.transform.parent;
                slot.Position = relPos;
                slot.Rotation = relRot;
                slot.Scale = scale;
            }
        }
    }

    public static void Untrack(BodyHost host)
    {
        if (host is null) return;
        for (int i = 0; i < host.Colliders.Count; i++)
        {
            Collider child = host.Colliders[i];
            if (child is not null && child.PoseSlot >= 0)
            {
                RemoveAt(child.PoseSlot);
            }
        }
        if (host.PoseSlot >= 0) RemoveAt(host.PoseSlot);
    }

    public static void Untrack(Collider collider)
    {
        if (collider is null) return;
        if (collider.PoseSlot >= 0) RemoveAt(collider.PoseSlot);
    }

    public static void Pull()
    {
        if (!PhysicsRuntime.Exists || s_count == 0) return;
        var world = PhysicsRuntime.World;
        var job = new ReadJob { Readings = s_readings };
        job.ScheduleReadOnlyByRef(s_transforms, 64).Complete();
        ReadOnlySpan<Reading> readings = s_readings.AsReadOnlySpan();

        for (int i = 0; i < s_count; i++)
        {
            Reading r = readings[i];
            if (r.Valid == 0) continue;
            ref Slot slot = ref s_slots[i];
            if (slot.Child is null)
            {
                BodyHost host = slot.Host;
                if (host is null) continue;
                bool moved = !SamePose(r.Position, r.Rotation, slot.Position, slot.Rotation, r.Position);
                bool scaleChanged = ScaleChanged(r.Scale, slot.Scale);
                if (moved)
                {
                    slot.Waiting = false;
                    BodyId body = host.Body;
                    if (body.IsValid)
                    {
                        var pose = new Pose(r.Position.ToCore(), r.Rotation.ToCore());
                        world.Bodies.SetPose(body, pose);
                        if (Interpolates(host)) world.Interpolation.Teleport(body, pose);
                    }
                    slot.Position = r.Position;
                    slot.Rotation = r.Rotation;
                }
                if (scaleChanged)
                {
                    slot.Scale = r.Scale;
                    if (host.Body.IsValid) PhysicsRuntime.MarkDirty(host);
                }
                // Parent is asked only for hosts already found changed: every Transform call crosses into native code.
                if (moved || scaleChanged) CheckParent(ref slot, host);
                // Without a parent the local position is the world position, so a difference means it got one.
                else if (slot.Parent is null && host.Rigidbody is not null && !r.LocalPosition.Equals(r.Position)) CheckParent(ref slot, host);
            }
            else
            {
                BodyHost host = slot.Host;
                if (host is null || host.PoseSlot < 0) continue;
                int rootSlot = host.PoseSlot;
                if (rootSlot >= s_count || readings[rootSlot].Valid == 0) continue;
                Reading root = readings[rootSlot];
                Quaternion invRoot = root.Rotation.Inverted();
                Vector3 relPos = invRoot * (r.Position - root.Position);
                Quaternion relRot = invRoot * r.Rotation;
                bool moved = !SamePose(relPos, relRot, slot.Position, slot.Rotation, r.Position);
                bool scaleChanged = ScaleChanged(r.Scale, slot.Scale);
                if (moved || scaleChanged)
                {
                    slot.Position = relPos;
                    slot.Rotation = relRot;
                    slot.Scale = r.Scale;
                    if (host.Body.IsValid) PhysicsRuntime.MarkMoved(host);
                }
            }
        }

        SyncLayers(world);
    }

    public static void Push()
    {
        if (!PhysicsRuntime.Exists) return;
        var world = PhysicsRuntime.World;
        var list = s_writeList;
        list.Clear();
        ReadOnlySpan<BodyId> bodies = world.Active.Bodies;
        ReadOnlySpan<Pose> poses = world.Active.Poses;
        if (bodies.Length >= ManyBodies && bodies.Length * 4 >= s_count) PushMany(world, bodies, poses);
        else for (int i = 0; i < bodies.Length; i++) AddWrite(PhysicsRuntime.Find(bodies[i]), poses[i]);
        ReadOnlySpan<BodyId> fell = world.Active.FellAsleep;
        for (int i = 0; i < fell.Length; i++) AddWrite(PhysicsRuntime.Find(fell[i]), world.Bodies.GetPose(fell[i]));
        // AddWrite cleared the mark of every host that is in the list already.
        for (int i = 0; i < s_waiting.Count; i++)
        {
            BodyHost host = s_waiting[i];
            if (host.PoseSlot >= 0 && s_slots[host.PoseSlot].Waiting && host.Body.IsValid) AddWrite(host, world.Bodies.GetPose(host.Body));
        }
        s_waiting.Clear();
        Write(list);
    }

    /// <summary>
    /// Hands the poses of thousands of awake bodies to the write job from all threads. A body below another Rigidbody goes to the list instead:
    /// it must be written after that one. Unity runs the job on several threads only for Transforms that have different roots.
    /// </summary>
    static unsafe void PushMany(PhysicsWorld world, ReadOnlySpan<BodyId> bodies, ReadOnlySpan<Pose> poses)
    {
        int count = bodies.Length;
        // ParentChanged reports a new parent at once. This is for a change Unity sent no message for; some bodies per step, going round.
        for (int n = Math.Max(64, count / 16); n > 0; n--)
        {
            if (s_depthCheckIndex >= count) s_depthCheckIndex = 0;
            RefreshDepth(PhysicsRuntime.Find(bodies[s_depthCheckIndex++]));
        }
        if (s_below.Length < count) s_below = new int[Math.Max(count, s_below.Length * 2)];
        s_belowCount = 0;
        fixed (Written* written = s_written.AsSpan())
        {
            s_writtenAt = written;
            s_active = world.Active;
            try { s_ranges.Run(count, 256, s_fill); }
            finally { s_writtenAt = null; s_active = null; }
        }
        s_writePasses++;
        var job = new WriteJob { Poses = s_written };
        job.ScheduleByRef(s_transforms).Complete();
        for (int i = 0; i < s_belowCount; i++) AddWrite(PhysicsRuntime.Find(bodies[s_below[i]]), poses[s_below[i]]);
    }

    /// <summary>Runs on many threads. Every body has its own slot, so no two threads write the same one.</summary>
    static unsafe void Fill(int from, int to)
    {
        ReadOnlySpan<BodyId> bodies = s_active.Bodies;
        ReadOnlySpan<Pose> poses = s_active.Poses;
        for (int i = from; i < to; i++)
        {
            BodyHost host = PhysicsRuntime.Find(bodies[i]);
            if (host is null || host.Rigidbody is null || host.PoseSlot < 0 || host.PoseSlot >= s_count) continue;
            ref Slot slot = ref s_slots[host.PoseSlot];
            if (host.Depth > 0) { s_below[Interlocked.Increment(ref s_belowCount) - 1] = i; continue; }
            slot.Waiting = false;
            slot.Position = poses[i].Position.ToUnity();
            slot.Rotation = poses[i].Rotation.ToUnity();
            s_writtenAt[host.PoseSlot] = new Written { Position = slot.Position, Rotation = slot.Rotation, Use = 1 };
        }
    }

    public static void Teleported(BodyHost host, Pose pose)
    {
        if (host is null || !PhysicsRuntime.Exists) return;
        var world = PhysicsRuntime.World;
        if (host.Body.IsValid)
        {
            if (Interpolates(host)) world.Interpolation.Place(host.Body, pose);
            if (host.PoseSlot >= 0 && host.PoseSlot < s_count)
            {
                if (!s_slots[host.PoseSlot].Waiting) s_waiting.Add(host);
                s_slots[host.PoseSlot].Waiting = true;
            }
        }
        // Stored pose stays the Transform's own: next Push writes it; Pull sees no move meanwhile.
    }

    public static void ResetInterpolated()
    {
        if (!PhysicsRuntime.Exists) return;
        var world = PhysicsRuntime.World;
        ReadOnlySpan<BodyId> bodies = world.Interpolation.Bodies;
        if (bodies.Length == 0) return;
        var list = s_writeList;
        list.Clear();
        for (int i = 0; i < bodies.Length; i++)
        {
            BodyHost host = PhysicsRuntime.Find(bodies[i]);
            if (host is null || host.PoseSlot < 0 || host.PoseSlot >= s_count || host.Transform is null) continue;
            ref Slot slot = ref s_slots[host.PoseSlot];
            host.Transform.GetPositionAndRotation(out Vector3 p, out Quaternion q);
            if (!SamePose(p, q, slot.Position, slot.Rotation, p) && !IsBodyPose(world, bodies[i], p, q)) continue;
            list.Add((host, world.Bodies.GetPose(bodies[i])));
        }
        Write(list);
    }

    public static void Interpolate(float alpha)
    {
        if (!PhysicsRuntime.Exists) return;
        var world = PhysicsRuntime.World;
        int count = world.Interpolation.Evaluate(alpha);
        if (count == 0) return;
        ReadOnlySpan<BodyId> bodies = world.Interpolation.Bodies;
        ReadOnlySpan<Pose> results = world.Interpolation.Results;
        var list = s_writeList;
        list.Clear();
        for (int i = 0; i < count; i++)
        {
            BodyHost host = PhysicsRuntime.Find(bodies[i]);
            if (host is null || host.PoseSlot < 0 || host.PoseSlot >= s_count || host.Transform is null) continue;
            ref Slot slot = ref s_slots[host.PoseSlot];
            host.Transform.GetPositionAndRotation(out Vector3 p, out Quaternion q);
            if (!SamePose(p, q, slot.Position, slot.Rotation, p) && !IsBodyPose(world, bodies[i], p, q)) continue;
            list.Add((host, results[i]));
        }
        Write(list);
    }

    /// <summary>A Transform set to its body's own pose is no move: scripts often write both.</summary>
    static bool IsBodyPose(PhysicsWorld world, BodyId body, Vector3 position, Quaternion rotation)
    {
        Pose pose = world.Bodies.GetPose(body);
        return SamePose(position, rotation, pose.Position.ToUnity(), pose.Rotation.ToUnity(), position);
    }

    public static void Clear()
    {
        for (int i = 0; i < s_count; i++)
        {
            ref Slot slot = ref s_slots[i];
            if (slot.Host is not null) slot.Host.PoseSlot = -1;
            if (slot.Child is not null) slot.Child.PoseSlot = -1;
            slot = default;
        }
        s_count = 0;
        s_staticIndex = 0;
        s_waiting.Clear();
        s_writeList.Clear();
        s_writeSorted.Clear();
        s_depthCheckIndex = 0;
        if (s_transforms.isCreated) s_transforms.Dispose();
        if (s_readings.IsCreated) s_readings.Dispose();
        if (s_written.IsCreated) s_written.Dispose();
    }

    /// <summary>Bodies with a Rigidbody every step, up to 2048 slots, beyond that going round; of the still ones 512 slots per step, going round, so thousands of them cost nothing noticeable.</summary>
    static void SyncLayers(PhysicsWorld world)
    {
        for (int left = Math.Min(LayersPerStep, s_count); left > 0; left--)
        {
            if (s_layerIndex >= s_count) s_layerIndex = 0;
            ref Slot slot = ref s_slots[s_layerIndex++];
            if (slot.Child is null && slot.Host?.Rigidbody is not null) SyncLayer(world, slot.Host);
        }
        for (int left = Math.Min(512, s_count); left > 0; left--)
        {
            if (s_staticIndex >= s_count) s_staticIndex = 0;
            ref Slot slot = ref s_slots[s_staticIndex++];
            if (slot.Child is null && slot.Host is not null && slot.Host.Rigidbody is null) SyncLayer(world, slot.Host);
        }
    }

    static void SyncLayer(PhysicsWorld world, BodyHost host)
    {
        if (!host.Body.IsValid) return;
        bool changed = false;
        for (int k = 0; k < host.Colliders.Count; k++)
        {
            Collider col = host.Colliders[k];
            if (col is null || col.Id.Value == 0) continue;
            int layer = col.Owner.layer;
            if (layer == world.Colliders.LayerOf(col.Id)) continue;
            world.Colliders.SetFlags(col.Id, layer, col.m_IsTrigger);
            changed = true;
        }
        if (!changed) return;
        world.Context.Colliders.Refresh(host.Body);
        world.UpdateLayer(host.Body, wakeNeighbours: host.Rigidbody is null);
        world.Context.RulesChanged(host.Body);
    }

    static void Write(List<(BodyHost Host, Pose Pose)> list)
    {
        int count = list.Count;
        if (count == 0) return;
        // Catches a reparent that kept the world pose, which change detection in Pull cannot see.
        if (count < 512)
        {
            for (int i = 0; i < count; i++) RefreshDepth(list[i].Host);
        }
        else
        {
            // Asking Unity for every parent is costly at this size, and ParentChanged has reported the new ones. Some per step, going round.
            int checks = Math.Max(64, count / 16);
            for (int n = 0; n < checks; n++)
            {
                if (s_depthCheckIndex >= count) s_depthCheckIndex = 0;
                RefreshDepth(list[s_depthCheckIndex++].Host);
            }
        }

        int maxDepth = 0;
        for (int i = 0; i < count; i++)
        {
            int depth = list[i].Host.Depth;
            if (depth > maxDepth) maxDepth = depth;
        }
        if (maxDepth == 0)
        {
            s_writePasses++;
            if (count >= 512 && count * 4 >= s_count) WriteEntriesParallel(list, count);
            else WriteEntries(list, count);
            return;
        }

        int buckets = maxDepth + 1;
        if (s_depthCounts.Count < buckets)
        {
            if (s_depthCounts.Capacity < buckets) s_depthCounts.Capacity = buckets;
            while (s_depthCounts.Count < buckets) s_depthCounts.Add(0);
        }
        for (int depth = 0; depth < buckets; depth++) s_depthCounts[depth] = 0;
        for (int i = 0; i < count; i++) s_depthCounts[ClampDepth(list[i].Host.Depth, maxDepth)]++;
        int offset = 0;
        for (int depth = 0; depth < buckets; depth++)
        {
            int c = s_depthCounts[depth];
            s_depthCounts[depth] = offset;
            offset += c;
        }
        if (s_writeSorted.Capacity < count) s_writeSorted.Capacity = count;
        while (s_writeSorted.Count < count) s_writeSorted.Add(default);
        if (s_writeSorted.Count > count) s_writeSorted.RemoveRange(count, s_writeSorted.Count - count);
        for (int i = 0; i < count; i++)
        {
            var entry = list[i];
            s_writeSorted[s_depthCounts[ClampDepth(entry.Host.Depth, maxDepth)]++] = entry;
        }
        s_writePasses++;
        WriteEntries(s_writeSorted, count);
    }

    static int ClampDepth(int depth, int maxDepth) => depth < 0 ? 0 : depth > maxDepth ? maxDepth : depth;

    static void WriteEntries(List<(BodyHost Host, Pose Pose)> entries, int count)
    {
        for (int i = 0; i < count; i++)
        {
            (BodyHost host, Pose pose) = entries[i];
            if (host.PoseSlot < 0 || host.PoseSlot >= s_count) continue;
            Transform t = host.Transform;
            if (t is null) continue;
            Vector3 wp = pose.Position.ToUnity();
            Quaternion wr = pose.Rotation.ToUnity();
            t.SetPositionAndRotation(wp, wr);
            ref Slot slot = ref s_slots[host.PoseSlot];
            slot.Position = wp;
            slot.Rotation = wr;
        }
    }

    static void WriteEntriesParallel(List<(BodyHost Host, Pose Pose)> entries, int count)
    {
        Span<Written> written = s_written.AsSpan();
        for (int i = 0; i < count; i++)
        {
            (BodyHost host, Pose pose) = entries[i];
            if (host.PoseSlot < 0 || host.PoseSlot >= s_count) continue;
            if (host.Transform is null) continue;
            Vector3 wp = pose.Position.ToUnity();
            Quaternion wr = pose.Rotation.ToUnity();
            written[host.PoseSlot] = new Written { Position = wp, Rotation = wr, Use = 1 };
            ref Slot slot = ref s_slots[host.PoseSlot];
            slot.Position = wp;
            slot.Rotation = wr;
        }
        var job = new WriteJob { Poses = s_written };
        job.ScheduleByRef(s_transforms).Complete();
    }

    // Parent differs from the one seen at tracking or last pull: depth is stale, for this host and the hosts below it.
    static void CheckParent(ref Slot slot, BodyHost host)
    {
        Transform t = slot.Transform;
        if (t is null) return;
        Transform parent = t.parent;
        if (ReferenceEquals(parent, slot.Parent)) return;
        ApplyReparent(ref slot, host, t, parent);
    }

    /// <summary>The host's Transform, or one above it, has a new parent. Unity tells every Rigidbody below as well, so only this one is looked at.</summary>
    public static void ParentChanged(BodyHost host)
    {
        if (host is null || host.PoseSlot < 0 || host.PoseSlot >= s_count) return;
        s_slots[host.PoseSlot].Parent = host.Transform.parent;
        host.Depth = CountRigidbodiesAbove(host.Transform);
    }

    static void RefreshDepth(BodyHost host)
    {
        if (host is null || host.Rigidbody is null || host.PoseSlot < 0 || host.PoseSlot >= s_count) return;
        ref Slot slot = ref s_slots[host.PoseSlot];
        if (slot.Child is not null) return;
        Transform t = slot.Transform;
        if (t is null) return;
        Transform parent = t.parent;
        if (ReferenceEquals(parent, slot.Parent)) return;
        ApplyReparent(ref slot, host, t, parent);
    }

    static void ApplyReparent(ref Slot slot, BodyHost host, Transform t, Transform parent)
    {
        slot.Parent = parent;
        host.Depth = host.Rigidbody is null ? 0 : CountRigidbodiesAbove(t);
        for (int i = 0; i < s_count; i++)
        {
            ref Slot other = ref s_slots[i];
            if (other.Child is not null) continue;
            BodyHost below = other.Host;
            if (below is null || ReferenceEquals(below, host) || below.Rigidbody is null) continue;
            if (!IsBelow(other.Transform, t)) continue;
            below.Depth = CountRigidbodiesAbove(other.Transform);
        }
    }

    static bool IsBelow(Transform t, Transform ancestor)
    {
        for (Transform p = t.parent; p != null; p = p.parent)
            if (ReferenceEquals(p, ancestor)) return true;
        return false;
    }

    static void AddWrite(BodyHost host, Pose pose)
    {
        if (host is null || host.Rigidbody is null || host.PoseSlot < 0) return;
        s_slots[host.PoseSlot].Waiting = false;
        s_writeList.Add((host, pose));
    }

    static ref Slot AddSlot(Transform transform)
    {
        s_transforms.Add(transform);
        ref Slot slot = ref s_slots[s_count++];
        slot.Transform = transform;
        return ref slot;
    }

    static void RemoveAt(int index)
    {
        if (index < 0 || index >= s_count) return;
        int last = s_count - 1;
        Slot removed = s_slots[index];
        if (removed.Child is not null) removed.Child.PoseSlot = -1;
        else if (removed.Host is not null) removed.Host.PoseSlot = -1;
        if (index != last)
        {
            s_slots[index] = s_slots[last];
            Slot moved = s_slots[index];
            if (moved.Child is not null) moved.Child.PoseSlot = index;
            else if (moved.Host is not null) moved.Host.PoseSlot = index;
        }
        s_transforms.RemoveAtSwapBack(index);
        s_slots[last] = default;
        s_count = last;
    }

    static void EnsureSlots(int needed)
    {
        if (s_transforms.isCreated && s_slots.Length >= needed) return;
        // A destroyed Transform cannot be added to the new array. Its host lets go of it in this flush anyway.
        for (int i = s_count - 1; i >= 0; i--)
            if (s_slots[i].Transform == null) RemoveAt(i);

        int capacity = s_slots is null ? 256 : s_slots.Length;
        while (capacity < needed) capacity *= 2;
        Array.Resize(ref s_slots, capacity);
        if (s_transforms.isCreated) s_transforms.Dispose();
        s_transforms = new TransformAccessArray(capacity);
        for (int i = 0; i < s_count; i++) s_transforms.Add(s_slots[i].Transform);
        if (s_readings.IsCreated) s_readings.Dispose();
        s_readings = new NativeArray<Reading>(capacity, Allocator.Persistent);
        if (s_written.IsCreated) s_written.Dispose();
        s_written = new NativeArray<Written>(capacity, Allocator.Persistent);
    }

    static Vector3 ScaleOf(Transform t) => ScaleOf(t.localToWorldMatrix, t.rotation);

    // Column lengths, negative for a mirrored axis: its column points against the rotated axis.
    static Vector3 ScaleOf(in Matrix4x4 m, Quaternion rotation)
    {
        Vector3 x = new(m.m00, m.m10, m.m20), y = new(m.m01, m.m11, m.m21), z = new(m.m02, m.m12, m.m22);
        return new Vector3(
            MathF.CopySign(x.magnitude, Vector3.Dot(x, rotation * new Vector3(1f, 0f, 0f))),
            MathF.CopySign(y.magnitude, Vector3.Dot(y, rotation * new Vector3(0f, 1f, 0f))),
            MathF.CopySign(z.magnitude, Vector3.Dot(z, rotation * new Vector3(0f, 0f, 1f))));
    }

    static int CountRigidbodiesAbove(Transform t)
    {
        int depth = 0;
        for (Transform parent = t.parent; parent != null; parent = parent.parent)
            if (parent.GetComponent<Rigidbody>() != null) depth++;
        return depth;
    }

    // Floats get coarser far from the origin, so the tolerance follows the world position, also for relative poses.
    static bool SamePose(Vector3 aPos, Quaternion aRot, Vector3 bPos, Quaternion bRot, Vector3 worldPosition)
    {
        float tolerance = PositionEpsilon * MathF.Max(1f, 0.1f * worldPosition.magnitude);
        if ((aPos - bPos).sqrMagnitude > tolerance * tolerance) return false;
        // q and -q are the same rotation.
        float sign = aRot.x * bRot.x + aRot.y * bRot.y + aRot.z * bRot.z + aRot.w * bRot.w < 0f ? -1f : 1f;
        float x = aRot.x - sign * bRot.x, y = aRot.y - sign * bRot.y, z = aRot.z - sign * bRot.z, w = aRot.w - sign * bRot.w;
        return x * x + y * y + z * z + w * w <= RotationEpsilon * RotationEpsilon;
    }

    static bool ScaleChanged(Vector3 a, Vector3 b) =>
        RelativeDiff(a.x, b.x) > ScaleRelativeEpsilon ||
        RelativeDiff(a.y, b.y) > ScaleRelativeEpsilon ||
        RelativeDiff(a.z, b.z) > ScaleRelativeEpsilon;

    static float RelativeDiff(float a, float b)
    {
        float denom = MathF.Max(MathF.Abs(a), MathF.Abs(b));
        if (denom <= 1e-12f) return MathF.Abs(a - b) > 1e-6f ? 1f : 0f;
        return MathF.Abs(a - b) / denom;
    }

    static bool Interpolates(BodyHost host) =>
        host.Rigidbody is not null && host.Rigidbody.m_Interpolate != RigidbodyInterpolation.None;
}
