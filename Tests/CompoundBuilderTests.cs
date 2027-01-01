using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Compound shape resolution, centre of mass and lifetimes.</summary>
public unsafe class CompoundBuilderTests
{
    // Jolt rays are origin + fraction * direction: the direction carries the length.
    static ColliderId Ray(WorldContext ctx, Vector3 origin, Vector3 direction)
    {
        var result = new RayCastResult();
        bool hit = JoltPhysics.NarrowPhaseQuery_CastRay(ctx.Query, origin.ToRVec3(), (direction * 100f).ToVec3(), &result);
        Assert.True(hit, "expected the ray to hit");
        return ctx.Colliders.Resolve(new BodyId(result.BodyID), result.SubShapeID2);
    }

    static IntPtr Sphere(float radius) => JoltPhysics.SphereShape_Create(radius);

    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    public void TwoSpheresRayResolveToRightCollider(int count)
    {
        using var w = new TestWorld(0);
        var spheres = new IntPtr[count];
        var parts = new CompoundPart[count];
        var ids = new ColliderId[count];
        for (int i = 0; i < count; i++)
        {
            spheres[i] = Sphere(1f);
            parts[i] = new CompoundPart { Shape = spheres[i], Position = new Vector3(3 * i, 0, 0), Rotation = Quaternion.Identity };
            ids[i] = new ColliderId((uint)(100 + i));
        }

        BodyShape shape = CompoundBuilder.Build(parts);
        Assert.NotEqual(IntPtr.Zero, shape.Compound);
        Assert.Equal(shape.Compound, shape.Root);
        BodyId body = w.Add(ids[0], shape.Root, default, BodyKind.Static);
        w.Context.Colliders.Set(body, shape.Compound, ids);

        for (int i = 0; i < count; i++)
        {
            var resolved = Ray(w.Context, new Vector3(3 * i, 0, -10f), new Vector3(0, 0, 1));
            Assert.Equal(ids[i], resolved);
        }

        foreach (IntPtr s in spheres) JoltPhysics.Shape_Release(s);
    }

    [Fact]
    public void ChangedCentreOfMassResolvesAndMatches()
    {
        using var w = new TestWorld(0);
        var s0 = Sphere(1f); var s1 = Sphere(1f);
        var parts = new[]
        {
            new CompoundPart { Shape = s0, Position = new Vector3(0, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = s1, Position = new Vector3(3, 0, 0), Rotation = Quaternion.Identity },
        };
        var ids = new[] { new ColliderId(201), new ColliderId(202) };
        var requested = new Vector3(0.25f, -0.5f, 0.75f);

        BodyShape shape = CompoundBuilder.Build(parts, requested);
        Assert.NotEqual(IntPtr.Zero, shape.Compound);
        Assert.NotEqual(shape.Compound, shape.Root);

        Vector3 com = JoltPhysics.Shape_GetCenterOfMass(shape.Root).ToNumerics();
        Assert.Equal(requested.X, com.X, 4);
        Assert.Equal(requested.Y, com.Y, 4);
        Assert.Equal(requested.Z, com.Z, 4);

        BodyId body = w.Add(ids[0], shape.Root, default, BodyKind.Static);
        w.Context.Colliders.Set(body, shape.Compound, ids);
        Assert.Equal(ids[0], Ray(w.Context, new Vector3(0, 0, -10f), new Vector3(0, 0, 1)));
        Assert.Equal(ids[1], Ray(w.Context, new Vector3(3, 0, -10f), new Vector3(0, 0, 1)));

        JoltPhysics.Shape_Release(s0);
        JoltPhysics.Shape_Release(s1);
    }

    [Fact]
    public void SinglePartHasZeroCompound()
    {
        using var w = new TestWorld(0);
        IntPtr sphere = Sphere(1f);
        var parts = new[] { new CompoundPart { Shape = sphere, Position = new Vector3(1, 2, 3), Rotation = Quaternion.Identity } };
        BodyShape shape = CompoundBuilder.Build(parts);
        Assert.Equal(IntPtr.Zero, shape.Compound);
        Assert.NotEqual(IntPtr.Zero, shape.Root);
        Assert.NotEqual(sphere, shape.Root);

        BodyId body = w.Add(new ColliderId(301), shape.Root, default, BodyKind.Static);
        Assert.Equal(new ColliderId(301), Ray(w.Context, new Vector3(1, 2, -10f), new Vector3(0, 0, 1)));
        JoltPhysics.Shape_Release(sphere);
    }

    [Fact]
    public void SinglePartAtOriginReusesTheShape()
    {
        using var w = new TestWorld(0);
        IntPtr sphere = Sphere(1f);
        var parts = new[] { new CompoundPart { Shape = sphere, Position = default, Rotation = Quaternion.Identity } };
        BodyShape shape = CompoundBuilder.Build(parts);
        Assert.Equal(IntPtr.Zero, shape.Compound);
        Assert.Equal(sphere, shape.Root);
        JoltPhysics.Shape_Release(shape.Root);
        JoltPhysics.Shape_Release(sphere);
    }

    [Fact]
    public void ReleasingPartsAfterBuildLeavesBodyWorking()
    {
        using var w = new TestWorld(0);
        var s0 = Sphere(1f); var s1 = Sphere(1f);
        var parts = new[]
        {
            new CompoundPart { Shape = s0, Position = new Vector3(0, 0, 0), Rotation = Quaternion.Identity },
            new CompoundPart { Shape = s1, Position = new Vector3(3, 0, 0), Rotation = Quaternion.Identity },
        };
        var ids = new[] { new ColliderId(401), new ColliderId(402) };
        BodyShape shape = CompoundBuilder.Build(parts);
        BodyId body = w.Add(ids[0], shape.Root, default, BodyKind.Static);
        w.Context.Colliders.Set(body, shape.Compound, ids);

        JoltPhysics.Shape_Release(s0);
        JoltPhysics.Shape_Release(s1);

        w.Step(100);
        Assert.Equal(ids[0], Ray(w.Context, new Vector3(0, 0, -10f), new Vector3(0, 0, 1)));
        Assert.Equal(ids[1], Ray(w.Context, new Vector3(3, 0, -10f), new Vector3(0, 0, 1)));
    }

    [Fact]
    public void BuildAndRelease5000RoundsDoNotCrash()
    {
        using var w = new TestWorld(0);
        for (int round = 0; round < 5000; round++)
        {
            var s0 = Sphere(1f); var s1 = Sphere(1f);
            var parts = new[]
            {
                new CompoundPart { Shape = s0, Position = new Vector3(0, 0, 0), Rotation = Quaternion.Identity },
                new CompoundPart { Shape = s1, Position = new Vector3(3, 0, 0), Rotation = Quaternion.Identity },
            };
            BodyShape shape = CompoundBuilder.Build(parts);
            JoltPhysics.Shape_Release(shape.Root);
            JoltPhysics.Shape_Release(s0);
            JoltPhysics.Shape_Release(s1);
        }
    }

    [Fact]
    public void NoPartsThrows()
    {
        Assert.Throws<ArgumentException>(() => CompoundBuilder.Build(ReadOnlySpan<CompoundPart>.Empty));
    }
}
