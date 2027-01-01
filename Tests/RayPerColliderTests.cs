using System;
using System.Collections.Generic;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Per-collider layer/trigger ray filters, the fast closest-hit path, and Raycast/RaycastAll agreement.</summary>
public sealed class RayPerColliderTests : IDisposable
{
    readonly PhysicsWorld _world = new(new WorldSettings { WorkerThreads = 2, Gravity = Vector3.Zero });

    public void Dispose() => _world.Dispose();

    static QueryFilter Filter(uint layers, bool sensors = true, bool backFaces = false) =>
        new() { Layers = layers, HitSensors = sensors, HitBackFaces = backFaces };

    ColliderId Alloc(int layer, bool trigger)
    {
        SurfaceMaterial material = SurfaceMaterial.Default;
        return _world.Colliders.Allocate(material, layer, trigger);
    }

    // One body, two box colliders side by side along +Z: collider 1 solid on layer 3 at z=3, collider 2 a trigger on layer 5 at z=6.
    (BodyId Body, ColliderId Solid, ColliderId Trigger) TwoColliderBody()
    {
        ColliderId solidId = Alloc(3, false);
        ColliderId triggerId = Alloc(5, true);
        IntPtr box = PrimitiveShapes.Box(new Vector3(1f));
        BodyShape shape = CompoundBuilder.Build([
            new() { Shape = box, Position = new Vector3(0, 0, 3), Rotation = Quaternion.Identity },
            new() { Shape = box, Position = new Vector3(0, 0, 6), Rotation = Quaternion.Identity },
        ]);
        BodyDesc d = BodyDesc.Default;
        d.Shape = shape.Root;
        d.Kind = BodyKind.Static;
        d.Pose = new Pose(Vector3.Zero, Quaternion.Identity);
        d.AllowSleep = false;
        BodyId body = _world.Bodies.Create(d, shape.Compound, [solidId, triggerId]);
        return (body, solidId, triggerId);
    }

    void SingleBox(Vector3 center)
    {
        ColliderId id = Alloc(0, false);
        IntPtr box = PrimitiveShapes.Box(new Vector3(1f));
        BodyDesc d = BodyDesc.Default;
        d.Shape = box;
        d.Kind = BodyKind.Static;
        d.Pose = new Pose(center, Quaternion.Identity);
        d.AllowSleep = false;
        _world.Bodies.Create(d, IntPtr.Zero, [id]);
    }

    BodyId BehindMesh(Vector3 meshCenter)
    {
        ColliderId id = Alloc(0, false);
        IntPtr box = PrimitiveShapes.Box(new Vector3(1f));
        BodyDesc d = BodyDesc.Default;
        d.Shape = box;
        d.Kind = BodyKind.Static;
        d.Pose = new Pose(new Vector3(0, 0, 6), Quaternion.Identity);
        d.AllowSleep = false;
        BodyId body = _world.Bodies.Create(d, IntPtr.Zero, [id]);
        IntPtr tri = MeshShapes.Mesh([new Vector3(-1, -1, 0), new Vector3(1, -1, 0), new Vector3(0, 1, 0)], [0, 1, 2], Vector3.One);
        ColliderId meshId = Alloc(0, false);
        BodyDesc md = BodyDesc.Default;
        md.Shape = tri;
        md.Kind = BodyKind.Static;
        md.Pose = new Pose(meshCenter, Quaternion.Identity);
        md.AllowSleep = false;
        _world.Bodies.Create(md, IntPtr.Zero, [meshId]);
        return body;
    }

    [Fact]
    public void TwoCollidersResolveByOwnLayerAndTrigger()
    {
        var (_, solid, trigger) = TwoColliderBody();
        WorldContext ctx = _world.Context;

        Assert.True(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 3), out RayHit solidHit));
        Assert.Equal(solid, solidHit.Collider);
        Assert.False(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 4), out _));

        Assert.False(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 5, sensors: false), out _));
        Assert.True(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 5, sensors: true), out RayHit triggerOn));
        Assert.Equal(trigger, triggerOn.Collider);

        Span<RayHit> all = new RayHit[4];
        int n = RayQueries.RaycastAll(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter((1u << 3) | (1u << 5)), all);
        Assert.Equal(2, n);
        var seen = new HashSet<ColliderId>();
        for (int i = 0; i < n; i++) seen.Add(all[i].Collider);
        Assert.Contains(solid, seen);
        Assert.Contains(trigger, seen);

        int onlySolid = RayQueries.RaycastAll(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 3), all);
        Assert.Equal(1, onlySolid);
        Assert.Equal(solid, all[0].Collider);

        int noSensors = RayQueries.RaycastAll(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 5, sensors: false), all);
        Assert.Equal(0, noSensors);
    }

    [Fact]
    public void LayerChangeChangesAnswer()
    {
        ColliderId id = Alloc(3, false);
        IntPtr box = PrimitiveShapes.Box(new Vector3(1f));
        BodyDesc d = BodyDesc.Default;
        d.Shape = box;
        d.Kind = BodyKind.Static;
        d.Pose = new Pose(new Vector3(0, 0, 3), Quaternion.Identity);
        d.AllowSleep = false;
        BodyId body = _world.Bodies.Create(d, IntPtr.Zero, [id]);
        WorldContext ctx = _world.Context;

        Assert.True(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 3), out RayHit before));
        Assert.Equal(id, before.Collider);

        _world.Colliders.SetFlags(id, 4, false);
        ctx.Colliders.Refresh(body);

        Assert.False(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 3), out _));
        Assert.True(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(1u << 4), out RayHit after));
        Assert.Equal(id, after.Collider);
    }

    [Fact]
    public void OriginInsideBoxIgnoresItAndFindsBehind()
    {
        SingleBox(Vector3.Zero);
        SingleBox(new Vector3(0, 0, 5));
        WorldContext ctx = _world.Context;

        Assert.True(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(0xFFFFFFFFu), out RayHit hit));
        Assert.Equal(4.5f, hit.Distance, 3);

        Span<RayHit> all = new RayHit[4];
        int n = RayQueries.RaycastAll(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(0xFFFFFFFFu), all);
        Assert.Equal(1, n);
        Assert.Equal(4.5f, all[0].Distance, 3);
    }

    [Fact]
    public void MeshBackFaceSeesWhatIsBehind()
    {
        BodyId behind = BehindMesh(new Vector3(0, 0, 3));
        WorldContext ctx = _world.Context;

        Assert.True(RayQueries.Raycast(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(0xFFFFFFFFu), out RayHit hit));
        Assert.Equal(behind, hit.Body);
        Assert.Equal(5.5f, hit.Distance, 3);

        Span<RayHit> all = new RayHit[4];
        int n = RayQueries.RaycastAll(ctx, Vector3.Zero, Vector3.UnitZ, 20f, Filter(0xFFFFFFFFu), all);
        Assert.Equal(1, n);
        Assert.Equal(behind, all[0].Body);
    }

    [Fact]
    public void RandomRaysAgreeBetweenRaycastAndRaycastAll()
    {
        var rng = new Random(20261231);
        for (int i = 0; i < 200; i++)
        {
            ColliderId id = Alloc(0, false);
            Vector3 at = new((float)(rng.NextDouble() * 40 - 20), (float)(rng.NextDouble() * 40 - 20), (float)(rng.NextDouble() * 40 - 20));
            uint kind = (uint)rng.Next(3);
            IntPtr shape = kind switch
            {
                0 => PrimitiveShapes.Box(new Vector3(1f, 1f, 1f)),
                1 => PrimitiveShapes.Sphere(0.7f),
                _ => MeshShapes.Mesh([new Vector3(-1, -1, 0), new Vector3(1, -1, 0), new Vector3(0, 1, 0)], [0, 1, 2], Vector3.One),
            };
            Quaternion rot = kind == 2
                ? Quaternion.CreateFromAxisAngle(Vector3.Normalize(new Vector3((float)rng.NextDouble(), (float)rng.NextDouble(), (float)rng.NextDouble())), (float)(rng.NextDouble() * MathF.PI * 2f))
                : Quaternion.Identity;
            BodyDesc d = BodyDesc.Default;
            d.Shape = shape;
            d.Kind = BodyKind.Static;
            d.Pose = new Pose(at, rot);
            d.AllowSleep = false;
            _world.Bodies.Create(d, IntPtr.Zero, [id]);
        }

        WorldContext ctx = _world.Context;
        QueryFilter filter = Filter(0xFFFFFFFFu);
        RayHit[] all = new RayHit[256];
        for (int ray = 0; ray < 2000; ray++)
        {
            Vector3 origin = new((float)(rng.NextDouble() * 40 - 20), (float)(rng.NextDouble() * 40 - 20), (float)(rng.NextDouble() * 40 - 20));
            Vector3 dir;
            do
            {
                dir = new Vector3((float)rng.NextDouble() * 2f - 1f, (float)rng.NextDouble() * 2f - 1f, (float)rng.NextDouble() * 2f - 1f);
            } while (dir.LengthSquared() < 1e-6f);
            dir = Vector3.Normalize(dir);

            bool hit = RayQueries.Raycast(ctx, origin, dir, 60f, filter, out RayHit one);
            int count = RayQueries.RaycastAll(ctx, origin, dir, 60f, filter, all);
            RayHit? nearest = null;
            for (int i = 0; i < count; i++)
                if (nearest == null || all[i].Distance < nearest.Value.Distance)
                    nearest = all[i];

            Assert.Equal(hit, nearest != null);
            if (!hit) continue;
            Assert.Equal(nearest!.Value.Collider, one.Collider);
            Assert.Equal(nearest.Value.Distance, one.Distance, 3);
        }
    }
}
