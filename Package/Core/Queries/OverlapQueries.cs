using System;
using System.Numerics;
using System.Runtime.InteropServices;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Finds colliders overlapping a sphere, box or capsule query shape; safe to call from any thread between steps.</summary>
public static unsafe class OverlapQueries
{
    sealed class Slot
    {
        public WorldContext Context;
        public ColliderId* Base;
        public int Length;
        public int Count;
        public bool AnyOnly;
        public Exception Error;
    }

    [ThreadStatic] static Slot t_slot;

    // Native code keeps this pointer between calls, so the delegate stays rooted in a static field.
    static readonly CollideShapeResultFn CollectFn = Collect;
    static readonly IntPtr CollectPtr = Marshal.GetFunctionPointerForDelegate(CollectFn);

    public static unsafe int Sphere(WorldContext context, Vector3 center, float radius, in QueryFilter filter, Span<ColliderId> results)
    {
        ArgumentNullException.ThrowIfNull(context);
        if (!(radius > 0f) || float.IsInfinity(radius) || results.Length == 0) return 0;
        return Run(context, ThreadShapes.Sphere(radius), new Pose(center, Quaternion.Identity), filter, results, false);
    }

    public static int Shape(WorldContext context, IntPtr shape, Pose pose, in QueryFilter filter, Span<ColliderId> results)
    {
        ArgumentNullException.ThrowIfNull(context);
        if (shape == IntPtr.Zero) throw new ArgumentException("The query shape must not be zero.", nameof(shape));
        if (results.Length == 0) return 0;
        return Run(context, shape, pose, filter, results, false);
    }

    public static bool Any(WorldContext context, IntPtr shape, Pose pose, in QueryFilter filter)
    {
        ArgumentNullException.ThrowIfNull(context);
        if (shape == IntPtr.Zero) throw new ArgumentException("The query shape must not be zero.", nameof(shape));
        return Run(context, shape, pose, filter, Span<ColliderId>.Empty, true) > 0;
    }

    static unsafe int Run(WorldContext context, IntPtr shape, Pose pose, in QueryFilter filter, Span<ColliderId> results, bool anyOnly)
    {
        QueryFilters.Begin(context, filter);
        Slot slot = t_slot ??= new Slot();
        slot.Context = context;
        slot.Length = results.Length;
        slot.Count = 0;
        slot.AnyOnly = anyOnly;
        slot.Error = null;
        int count = 0;
        fixed (ColliderId* basePtr = results)
        {
            slot.Base = basePtr;
            try
            {
                var settings = stackalloc CollideShapeSettings[1];
                JoltPhysics.CollideShapeSettings_Init(settings);
                settings[0].MaxSeparationDistance = 0f;
                settings[0].BackFaceMode = BackFaceMode.Collide;
                Vector3 com = JoltPhysics.Shape_GetCenterOfMass(shape).ToNumerics();
                Mat44 transform = Convert.ToMat44(pose.Position + Vector3.Transform(com, pose.Rotation), pose.Rotation);
                JoltPhysics.NarrowPhaseQuery_CollideShape2(context.Query, shape, Vector3.One.ToVec3(), transform, settings,
                    pose.Position.ToRVec3(), CollectPtr, null, IntPtr.Zero, QueryFilters.Layers, QueryFilters.Bodies, IntPtr.Zero);
                if (slot.Error != null) throw slot.Error;
                count = slot.Count;
            }
            finally
            {
                slot.Context = null;
                slot.Base = null;
                slot.Length = 0;
                slot.Count = 0;
                slot.AnyOnly = false;
                slot.Error = null;
            }
        }
        return count;
    }

    static unsafe void Collect(void* userData, CollideShapeResult* result)
    {
        try
        {
            Slot slot = t_slot;
            if (slot == null || result == null || slot.Context == null) return;
            ColliderId id = slot.Context.Colliders.Resolve(new BodyId(result->BodyID2), result->SubShapeID2);
            if (id.Value == 0) return;
            if (!QueryFilters.Passes(id)) return;
            if (slot.AnyOnly) { slot.Count = 1; return; }
            if (slot.Count >= slot.Length) return;
            for (int i = 0; i < slot.Count; i++)
                if (slot.Base[i] == id) return;
            slot.Base[slot.Count++] = id;
        }
        catch (Exception ex) { t_slot.Error ??= ex; }
    }
}
