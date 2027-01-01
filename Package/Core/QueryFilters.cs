using System; using System.Runtime.InteropServices; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Native filters shared by all queries. Each thread sets its own values with <see cref="Begin"/>, so queries can run in parallel.</summary>
internal static unsafe class QueryFilters
{
    [ThreadStatic] static uint t_layers; [ThreadStatic] static bool t_sensors; [ThreadStatic] static ColliderMap t_map; [ThreadStatic] static bool t_open;
    // Native code keeps these pointers, so the delegates must stay referenced.
    static readonly ObjectLayerFilterFn LayerFn = (_, layer) => (t_layers & (1u << LayerMatrix.LayerOf(layer))) != 0;
    static readonly BodyFilterFn BodyFn = (_, body) => t_map == null || t_map.AnyPasses(new BodyId(body), t_layers, t_sensors);
    static readonly BodyFilterLockedFn LockedFn = (_, body) => t_map != null || t_sensors || JoltPhysics.Body_IsSensor(body) == 0;
    static readonly IntPtr s_layers = JoltPhysics.ObjectLayerFilter_Create(Marshal.GetFunctionPointerForDelegate(LayerFn), null);
    static readonly IntPtr s_bodies = JoltPhysics.BodyFilter_Create(Marshal.GetFunctionPointerForDelegate(BodyFn), Marshal.GetFunctionPointerForDelegate(LockedFn), null);
    /// <summary>Pass as olFilter. None with a collider table: the layers of the body say nothing then, and Jolt would call back for every body near.</summary>
    public static IntPtr Layers => t_map != null ? IntPtr.Zero : s_layers;
    /// <summary>Pass as bodyFilter. Without a filter Jolt makes no calls back into managed code for every body near.</summary>
    public static IntPtr Bodies => t_open ? IntPtr.Zero : s_bodies;
    /// <summary>With a collider table, whole bodies are skipped here and the collector must still ask <see cref="Passes"/> for each hit collider.</summary>
    public static void Begin(WorldContext context, in QueryFilter filter)
    {
        t_layers = filter.Layers; t_sensors = filter.HitSensors; t_map = context.Colliders.Table != null ? context.Colliders : null;
        t_open = context.Colliders.AllPass(filter.Layers, filter.HitSensors);
    }
    public static bool Passes(ColliderId collider) => t_open || t_map == null || t_map.Passes(collider, t_layers, t_sensors);
}
