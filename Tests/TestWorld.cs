using System; using System.Collections.Generic; using System.Numerics; using Evergine.Bindings.JoltPhysics;
[assembly: Xunit.CollectionBehavior(DisableTestParallelization = true)]
namespace AxlePhysics.Tests;

/// <summary>A context plus the few raw bodies a test needs, so tests do not depend on other slices.</summary>
public sealed unsafe class TestWorld : IDisposable
{
    public readonly WorldContext Context; readonly List<uint> _ids = new();
    public TestWorld(int workers = 2) => Context = new WorldContext(new WorldSettings { WorkerThreads = workers });
    public BodyId Box(ColliderId id, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Static, int layer = 0, bool sensor = false) => Add(id, JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f), at, kind, layer, sensor);
    public BodyId Ball(ColliderId id, float radius, Vector3 at, BodyKind kind = BodyKind.Dynamic, int layer = 0, bool sensor = false) => Add(id, JoltPhysics.SphereShape_Create(radius), at, kind, layer, sensor);
    public BodyId Add(ColliderId id, IntPtr shape, Vector3 at, BodyKind kind, int layer = 0, bool sensor = false)
    {
        BodyCreationSettings s = default; JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = shape; s.Position = at.ToRVec3(); s.MotionType = kind switch { BodyKind.Static => MotionType.Static, BodyKind.Kinematic => MotionType.Kinematic, _ => MotionType.Dynamic };
        s.ObjectLayer = LayerMatrix.ObjectLayer(layer, kind != BodyKind.Static); s.IsSensor = sensor ? 1 : 0; s.AllowDynamicOrKinematic = 1;
        uint b = JoltPhysics.BodyInterface_CreateBody(Context.Bodies, &s); JoltPhysics.BodyInterface_AddBody(Context.Bodies, b, kind == BodyKind.Static ? Activation.DontActivate : Activation.Activate);
        _ids.Add(b); var body = new BodyId(b); Context.Colliders.Set(body, IntPtr.Zero, new[] { id }); return body;
    }
    public Vector3 PositionOf(BodyId b) => JoltPhysics.BodyInterface_GetPosition(Context.Bodies, b.Value).ToNumerics();
    public bool IsAtRest(BodyId b) => JoltPhysics.BodyInterface_IsAdded(Context.Bodies, b.Value) && !JoltPhysics.BodyInterface_IsActive(Context.Bodies, b.Value);
    public void Wake(BodyId b) => JoltPhysics.BodyInterface_ActivateBody(Context.Bodies, b.Value);
    public void Teleport(BodyId b, Vector3 to) => JoltPhysics.BodyInterface_SetPosition(Context.Bodies, b.Value, to.ToRVec3(), Activation.Activate);
    public void Step(int times = 1) { for (int i = 0; i < times; i++) Context.Step(0.02f); }
    public void Dispose() { foreach (uint b in _ids) { JoltPhysics.BodyInterface_RemoveBody(Context.Bodies, b); JoltPhysics.BodyInterface_DestroyBody(Context.Bodies, b); } Context.Dispose(); }
}
