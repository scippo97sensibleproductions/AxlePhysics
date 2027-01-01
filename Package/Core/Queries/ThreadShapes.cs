using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
namespace AxlePhysics;

/// <summary>Small shapes built by queries, cached per thread. Borrowed: the caller never releases them.</summary>
public static class ThreadShapes
{
    const int Size = 16;
    const int BoxKind = 0, CapsuleKind = 1, SphereKind = 2;

    sealed class Cache
    {
        public readonly Entry[] Entries = new Entry[Size];
        public int Next;
    }

    struct Entry
    {
        public IntPtr Shape;
        public int Kind;
        public Vector3 Key;
    }

    static readonly Lock s_gate = new();
    static readonly List<Cache> s_caches = [];
    [ThreadStatic] static Cache t_cache;

    static Cache Current
    {
        get
        {
            Cache cache = t_cache;
            if (cache != null) return cache;
            cache = new Cache();
            lock (s_gate) { s_caches.Add(cache); }
            t_cache = cache;
            return cache;
        }
    }

    public static IntPtr Sphere(float radius) => Get(SphereKind, new Vector3(radius, 0f, 0f));

    public static IntPtr Box(Vector3 halfExtents) => Get(BoxKind, halfExtents);

    /// <summary>Length is the distance between the two end-sphere centres, along Y.</summary>
    public static IntPtr Capsule(float length, float radius) => Get(CapsuleKind, new Vector3(length, radius, 0f));

    static IntPtr Get(int kind, Vector3 key)
    {
        Cache cache = Current;
        Entry[] entries = cache.Entries;
        for (int i = 0; i < entries.Length; i++)
        {
            if (entries[i].Shape != IntPtr.Zero && entries[i].Kind == kind && entries[i].Key == key)
                return entries[i].Shape;
        }

        IntPtr shape = kind switch
        {
            BoxKind => PrimitiveShapes.Box(new Vector3(key.X * 2f, key.Y * 2f, key.Z * 2f)),
            CapsuleKind => PrimitiveShapes.Capsule(key.X + 2f * key.Y, key.Y, 1),
            _ => PrimitiveShapes.Sphere(key.X),
        };

        int slot = cache.Next;
        cache.Next = (slot + 1) & (Size - 1);
        if (entries[slot].Shape != IntPtr.Zero) ShapeTools.Release(entries[slot].Shape);
        entries[slot] = new Entry { Shape = shape, Kind = kind, Key = key };
        return shape;
    }

    /// <summary>Only when no query runs: releases and zeroes every cache, keeping the objects for reuse.</summary>
    internal static void ReleaseAll()
    {
        lock (s_gate)
        {
            foreach (Cache cache in s_caches)
            {
                cache.Next = 0;
                for (int i = 0; i < cache.Entries.Length; i++)
                {
                    IntPtr shape = cache.Entries[i].Shape;
                    if (shape == IntPtr.Zero) continue;
                    cache.Entries[i].Shape = IntPtr.Zero;
                    cache.Entries[i].Kind = 0;
                    cache.Entries[i].Key = default;
                    ShapeTools.Release(shape);
                }
            }
        }
    }
}
