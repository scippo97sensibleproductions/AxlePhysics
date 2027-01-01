using System;
using System.Collections.Generic;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>BodyStore.SetShape preserves pose/mass and swaps colliders; multi-collider bodies report every collider; kinematic triggers need SetMeetsNonDynamic.</summary>
public sealed class BodyShapeSwapTests : IDisposable
{
    const float Dt = 0.02f;
    readonly PhysicsWorld _world = new(new WorldSettings { WorkerThreads = 2, Gravity = new Vector3(0, -9.81f, 0) });

    public void Dispose() => _world.Dispose();

    ColliderId Alloc(int layer = 0, bool trigger = false) =>
        _world.Colliders.Allocate(SurfaceMaterial.Default, layer, trigger);

    BodyId CreateBox(ColliderId id, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Dynamic, bool sensor = false, float gravity = 1f)
    {
        IntPtr shape = PrimitiveShapes.Box(half * 2f);
        BodyDesc d = BodyDesc.Default;
        d.Shape = shape;
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.Sensor = sensor;
        d.GravityFactor = gravity;
        d.AllowSleep = false;
        return _world.Bodies.Create(d, IntPtr.Zero, [id]);
    }

    static bool Same(Vector3 a, Vector3 b, float eps = 1e-4f) => Vector3.Distance(a, b) < eps;
    static bool SameQuat(Quaternion a, Quaternion b) => MathF.Abs(Quaternion.Dot(a, b)) > 0.999999f;

    static int CountEnterFor(IReadOnlyList<ContactChange> changes, ColliderId a, ColliderId b)
    {
        int n = 0;
        for (int i = 0; i < changes.Count; i++)
        {
            ContactChange c = changes[i];
            if (c.Phase != ContactPhase.Enter) continue;
            if ((c.A.Equals(a) && c.B.Equals(b)) || (c.A.Equals(b) && c.B.Equals(a))) n++;
        }
        return n;
    }

    void StepUntilEnter(ColliderId a, ColliderId b, int maxSteps = 300)
    {
        for (int i = 0; i < maxSteps; i++)
        {
            _world.Step(Dt);
            if (CountEnterFor(_world.Changes, a, b) > 0) return;
        }
        Assert.True(false, $"no Enter for {a.Value}/{b.Value} within {maxSteps} steps");
    }

    [Fact]
    public void SetShapeMidAirKeepsPoseVelocityMassAndRestsAtNewRadius()
    {
        ColliderId floorId = Alloc();
        ColliderId boxId = Alloc();
        CreateBox(floorId, new Vector3(10f, 0.5f, 10f), new Vector3(0, -0.5f, 0), BodyKind.Static);
        BodyId body = CreateBox(boxId, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 3f, 0));
        _world.Bodies.SetVelocity(body, new Vector3(1f, -1f, 2f));
        // A few steps so it is genuinely mid-air and moving.
        _world.Step(Dt); _world.Step(Dt);
        Pose before = _world.Bodies.GetPose(body);
        Vector3 velBefore = _world.Bodies.GetVelocity(body);
        float massBefore = _world.Mass.GetMass(body);
        Assert.True(before.Position.Y > 1.5f, $"expected mid-air, y={before.Position.Y}");

        IntPtr sphere = PrimitiveShapes.Sphere(1.2f);
        ColliderId sphereId = Alloc();
        _world.Bodies.SetShape(body, sphere, IntPtr.Zero, [sphereId]);

        Pose after = _world.Bodies.GetPose(body);
        Assert.True(Same(before.Position, after.Position), $"pose moved: {before.Position} -> {after.Position}");
        Assert.True(SameQuat(before.Rotation, after.Rotation), "rotation changed by SetShape");
        Assert.True(Same(velBefore, _world.Bodies.GetVelocity(body), 1e-3f),
            $"velocity changed: {velBefore} -> {_world.Bodies.GetVelocity(body)}");
        Assert.True(MathF.Abs(massBefore - _world.Mass.GetMass(body)) < 1e-3f,
            $"mass changed: {massBefore} -> {_world.Mass.GetMass(body)}");

        // Let it come to rest on the floor (top at y=0): centre must sit at the sphere radius.
        // It keeps rolling from its horizontal velocity, so stop as soon as it settles on the floor.
        float restY = float.NaN;
        for (int i = 0; i < 200; i++)
        {
            _world.Step(Dt);
            Vector3 v = _world.Bodies.GetVelocity(body);
            if (MathF.Abs(v.Y) < 0.01f && _world.Bodies.GetPose(body).Position.Y > 0.5f)
            {
                restY = _world.Bodies.GetPose(body).Position.Y;
                break;
            }
        }
        Assert.True(MathF.Abs(restY - 1.2f) < 0.1f, $"sphere should rest at y≈1.2, got {restY}");
    }

    [Fact]
    public void SetShapeToCompoundWithFarCentreOfMassKeepsPose()
    {
        ColliderId id1 = Alloc();
        BodyId body = CreateBox(id1, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(2f, 2f, 2f), BodyKind.Dynamic, gravity: 0f);
        Pose before = _world.Bodies.GetPose(body);

        IntPtr small = PrimitiveShapes.Box(new Vector3(0.4f, 0.4f, 0.4f));
        BodyShape compound = CompoundBuilder.Build(new[]
        {
            new CompoundPart { Shape = small, Position = new Vector3(3f, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = small, Position = new Vector3(3f, 1f, 0), Rotation = Quaternion.Identity },
        });
        ColliderId id2 = Alloc(), id3 = Alloc();
        _world.Bodies.SetShape(body, compound.Root, compound.Compound, [id2, id3]);

        Pose after = _world.Bodies.GetPose(body);
        Assert.True(Same(before.Position, after.Position), $"pose moved: {before.Position} -> {after.Position}");
        Assert.True(SameQuat(before.Rotation, after.Rotation), "rotation changed by SetShape");
    }

    [Fact]
    public void SetShapeRayResolvesToNewCollidersNeverOld()
    {
        ColliderId oldId = Alloc(layer: 0);
        BodyId body = CreateBox(oldId, new Vector3(1f, 1f, 1f), Vector3.Zero, BodyKind.Static);
        WorldContext ctx = _world.Context;
        QueryFilter all = new() { Layers = 0xFFFFFFFFu, HitSensors = true };

        // Ray from above hits the box top (y=1). Resolve must be the old id now.
        Assert.True(RayQueries.Raycast(ctx, new Vector3(0, 5f, 0), new Vector3(0, -1f, 0), 20f, all, out RayHit before));
        Assert.Equal(oldId, before.Collider);

        // Swap to a larger sphere on the same body, new collider id.
        IntPtr sphere = PrimitiveShapes.Sphere(2f);
        ColliderId newId = Alloc(layer: 0);
        _world.Bodies.SetShape(body, sphere, IntPtr.Zero, [newId]);

        Assert.True(RayQueries.Raycast(ctx, new Vector3(0, 5f, 0), new Vector3(0, -1f, 0), 20f, all, out RayHit after));
        Assert.Equal(newId, after.Collider);
        Assert.NotEqual(oldId, after.Collider);
        // Sphere radius 2 with body at origin: top at y=2, hit distance 3.
        Assert.True(MathF.Abs(after.Distance - 3f) < 0.01f, $"expected hit at distance 3, got {after.Distance}");
    }

    [Fact]
    public void TwoBoxesSideBySideReportEnterForBothColliders()
    {
        ColliderId floorId = Alloc();
        CreateBox(floorId, new Vector3(10f, 0.5f, 10f), new Vector3(0, -0.5f, 0), BodyKind.Static);

        ColliderId left = Alloc(), right = Alloc();
        IntPtr box = PrimitiveShapes.Box(new Vector3(1f, 1f, 1f));
        BodyShape shape = CompoundBuilder.Build(new[]
        {
            new CompoundPart { Shape = box, Position = new Vector3(-0.75f, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = box, Position = new Vector3(0.75f, 0, 0), Rotation = Quaternion.Identity },
        });
        BodyDesc d = BodyDesc.Default;
        d.Shape = shape.Root;
        d.Kind = BodyKind.Dynamic;
        d.Pose = new Pose(new Vector3(0, 1.5f, 0), Quaternion.Identity);
        d.AllowSleep = false;
        BodyId body = _world.Bodies.Create(d, shape.Compound, [left, right]);

        StepUntilEnter(floorId, left);
        // The second collider's Enter may land in the same or the next step.
        bool sawRight = CountEnterFor(_world.Changes, floorId, right) > 0;
        for (int i = 0; i < 30 && !sawRight; i++)
        {
            _world.Step(Dt);
            sawRight = CountEnterFor(_world.Changes, floorId, right) > 0;
        }
        Assert.True(sawRight, "second collider never reported Enter");
        Assert.True(_world.Bodies.GetPose(body).Position.Y < 0.7f, $"body should rest on floor, y={_world.Bodies.GetPose(body).Position.Y}");
    }

    [Fact]
    public void SetShapeFromOneBoxToTwoReportsEnterForBothColliders()
    {
        ColliderId floorId = Alloc();
        CreateBox(floorId, new Vector3(10f, 0.5f, 10f), new Vector3(0, -0.5f, 0), BodyKind.Static);

        ColliderId single = Alloc();
        BodyId body = CreateBox(single, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0));

        ColliderId left = Alloc(), right = Alloc();
        IntPtr box = PrimitiveShapes.Box(new Vector3(1f, 1f, 1f));
        BodyShape shape = CompoundBuilder.Build(new[]
        {
            new CompoundPart { Shape = box, Position = new Vector3(-0.75f, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = box, Position = new Vector3(0.75f, 0, 0), Rotation = Quaternion.Identity },
        });
        _world.Bodies.SetShape(body, shape.Root, shape.Compound, [left, right]);

        // Resting flat: bottoms at y=0. Pose stays where it was (y=2), so lift slightly is fine; it falls flat.
        bool sawLeft = false, sawRight = false;
        for (int i = 0; i < 300 && !(sawLeft && sawRight); i++)
        {
            _world.Step(Dt);
            sawLeft |= CountEnterFor(_world.Changes, floorId, left) > 0;
            sawRight |= CountEnterFor(_world.Changes, floorId, right) > 0;
        }
        Assert.True(sawLeft, "left collider never reported Enter after SetShape");
        Assert.True(sawRight, "right collider never reported Enter after SetShape");
        Assert.True(_world.Bodies.GetPose(body).Position.Y < 0.7f, $"body should rest on floor, y={_world.Bodies.GetPose(body).Position.Y}");
    }

    [Fact]
    public void KinematicTriggerReportsEnterAfterSetMeetsNonDynamic()
    {
        ColliderId floorId = Alloc();
        CreateBox(floorId, new Vector3(10f, 0.5f, 10f), new Vector3(0, -0.5f, 0), BodyKind.Static);

        ColliderId triggerId = Alloc(trigger: true);
        BodyId kin = CreateBox(triggerId, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 3f, 0), BodyKind.Kinematic, sensor: true, gravity: 0f);

        // Without the flag a kinematic body does not meet static bodies: no Enter.
        for (int i = 0; i < 60; i++)
        {
            _world.Step(Dt);
            Assert.Equal(0, CountEnterFor(_world.Changes, floorId, triggerId));
        }

        // Calling twice in a row must be harmless.
        _world.Bodies.SetMeetsNonDynamic(kin, true);
        _world.Bodies.SetMeetsNonDynamic(kin, true);

        // Move it down into the floor box.
        _world.Bodies.MoveKinematic(kin, new Pose(new Vector3(0, 0.4f, 0), Quaternion.Identity), Dt);
        StepUntilEnter(floorId, triggerId, 120);
    }
}
