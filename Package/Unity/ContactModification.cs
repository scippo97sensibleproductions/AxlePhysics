using System;
using System.Threading;
using Unity.Collections;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Unity's contact modification event on top of the core contact editor. Main thread writes entries; Jolt workers only read them.</summary>
internal static unsafe class ContactModification
{
    internal struct Entry
    {
        public uint Id;
        public EntityId Collider, Body;
        public Pose Local;
    }

    static Entry[] s_entries = Array.Empty<Entry>();

    static readonly Editor s_editor = new();
    internal static Action<PhysicsScene, NativeArray<ModifiableContactPair>> Handlers;

    static NativeArray<ModifiableContactPair>[] s_buffers;
    static int[] s_taken;

    [ThreadStatic] static int t_index = -1;

    internal static int Count => s_entries.Length;

    internal static void Place(ColliderId id, EntityId collider, EntityId body, in Pose local)
    {
        if (id.Value == 0) return;
        int slot = (int)(id.Value & 0xFFFFF);
        Ensure(slot + 1);
        s_entries[slot] = new Entry { Id = id.Value, Collider = collider, Body = body, Local = local };
    }

    static void Ensure(int needed)
    {
        if (s_entries.Length >= needed) return;
        int size = s_entries.Length == 0 ? 4096 : s_entries.Length;
        while (size < needed) size *= 2;
        Array.Resize(ref s_entries, size);
    }

    internal static Entry Find(ColliderId id)
    {
        if (id.Value == 0) return default;
        int slot = (int)(id.Value & 0xFFFFF);
        if (slot < 0 || slot >= s_entries.Length) return default;
        Entry entry = s_entries[slot];
        return entry.Id == id.Value ? entry : default;
    }

    internal static void Add(Action<PhysicsScene, NativeArray<ModifiableContactPair>> handler)
    {
        if (handler == null) return;
        Handlers += handler;
        EnsureBuffers();
        Changed();
    }

    internal static void Remove(Action<PhysicsScene, NativeArray<ModifiableContactPair>> handler)
    {
        if (handler == null) return;
        Handlers -= handler;
        Changed();
    }

    internal static void Changed()
    {
        if (!PhysicsRuntime.Exists) return;
        PhysicsWorld world = PhysicsRuntime.World;
        if (world.Context.IsStepping) return;
        world.ContactEditor = Handlers != null ? (IContactEditor)s_editor : null;
    }

    internal static void BeforeStep(PhysicsWorld world)
    {
        if (Handlers == null)
        {
            if (world.ContactEditor != null) world.ContactEditor = null;
            return;
        }
        EnsureBuffers();
        if (!ReferenceEquals(world.ContactEditor, s_editor)) world.ContactEditor = s_editor;
    }

    internal static void EnsureBuffers()
    {
        if (s_buffers != null) return;
        int count = Environment.ProcessorCount + 2;
        s_buffers = new NativeArray<ModifiableContactPair>[count];
        for (int i = 0; i < count; i++)
            s_buffers[i] = new NativeArray<ModifiableContactPair>(1, Allocator.Persistent);
        s_taken = new int[count];
    }

    internal static void Shutdown()
    {
        if (s_buffers != null)
        {
            for (int i = 0; i < s_buffers.Length; i++) s_buffers[i].Dispose();
            s_buffers = null;
            s_taken = null;
        }
        Array.Clear(s_entries, 0, s_entries.Length);
        t_index = -1;
    }

    internal sealed class Editor : IContactEditor
    {
        public void Edit(ref EditableContact contact)
        {
            Action<PhysicsScene, NativeArray<ModifiableContactPair>> handlers = Handlers;
            if (handlers == null) return;
            NativeArray<ModifiableContactPair> buffer = Rent(out int index);
            try
            {
                fixed (EditableContact* p = &contact)
                    buffer[0] = new ModifiableContactPair(p);
                handlers(Physics.defaultPhysicsScene, buffer);
            }
            finally
            {
                Return(index);
            }
        }

        static NativeArray<ModifiableContactPair> Rent(out int index)
        {
            var buffers = s_buffers;
            var taken = s_taken;
            if (buffers == null) throw new InvalidOperationException("Contact modification buffers are not ready.");
            int count = buffers.Length;
            int start;
            if (t_index < 0 || t_index >= count)
            {
                start = Environment.CurrentManagedThreadId % count;
                if (start < 0) start += count;
                t_index = start;
            }
            else start = t_index;

            var spin = new SpinWait();
            while (true)
            {
                for (int k = 0; k < count; k++)
                {
                    int i = (start + k) % count;
                    if (Interlocked.CompareExchange(ref taken[i], 1, 0) == 0)
                    {
                        t_index = i;
                        index = i;
                        return buffers[i];
                    }
                }
                spin.SpinOnce();
            }
        }

        static void Return(int index)
        {
            var taken = s_taken;
            if (taken == null) return;
            Interlocked.Exchange(ref taken[index], 0);
        }
    }
}
