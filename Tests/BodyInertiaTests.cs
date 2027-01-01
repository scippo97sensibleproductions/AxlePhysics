using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Centre of mass and principal inertia for boxes, hulls and a triangle mesh, built with Jolt shapes.</summary>
public sealed class BodyInertiaTests
{
    static void Approx(float actual, float expected, float tol, string what)
        => Assert.True(MathF.Abs(actual - expected) <= tol, $"{what}: expected {expected}, got {actual}");

    static void RelApprox(float actual, float expected, float relTol, string what)
    {
        float tol = MathF.Abs(expected) * relTol;
        Assert.True(MathF.Abs(actual - expected) <= tol, $"{what}: expected {expected} (+/-{tol}), got {actual}");
    }

    static void CentreApprox(Vector3 actual, Vector3 expected, float tol, string what)
    {
        Approx(actual.X, expected.X, tol, what + " X");
        Approx(actual.Y, expected.Y, tol, what + " Y");
        Approx(actual.Z, expected.Z, tol, what + " Z");
    }

    static Quaternion RotZ(float degrees)
        => Quaternion.CreateFromAxisAngle(Vector3.UnitZ, degrees * MathF.PI / 180f);

    static IntPtr Box(float sx, float sy, float sz)
        => PrimitiveShapes.Box(new Vector3(sx, sy, sz));

    static CompoundPart Part(IntPtr shape, Vector3 position, Quaternion rotation = default)
        => new() { Shape = shape, Position = position, Rotation = rotation == default ? Quaternion.Identity : rotation };

    // Rebuilds R * diag * R^T from a BodyInertia result.
    static (double, double, double, double, double, double) Rebuild(BodyInertia r)
    {
        Quaternion q = r.Rotation;
        double x = q.X, y = q.Y, z = q.Z, w = q.W;
        double r00 = 1.0 - 2.0 * (y * y + z * z);
        double r01 = 2.0 * (x * y - z * w);
        double r02 = 2.0 * (x * z + y * w);
        double r10 = 2.0 * (x * y + z * w);
        double r11 = 1.0 - 2.0 * (x * x + z * z);
        double r12 = 2.0 * (y * z - x * w);
        double r20 = 2.0 * (x * z - y * w);
        double r21 = 2.0 * (y * z + x * w);
        double r22 = 1.0 - 2.0 * (x * x + y * y);
        double d0 = r.Diagonal.X, d1 = r.Diagonal.Y, d2 = r.Diagonal.Z;
        double a00 = r00 * d0 * r00 + r01 * d1 * r01 + r02 * d2 * r02;
        double a01 = r00 * d0 * r10 + r01 * d1 * r11 + r02 * d2 * r12;
        double a02 = r00 * d0 * r20 + r01 * d1 * r21 + r02 * d2 * r22;
        double a11 = r10 * d0 * r10 + r11 * d1 * r11 + r12 * d2 * r12;
        double a12 = r10 * d0 * r20 + r11 * d1 * r21 + r12 * d2 * r22;
        double a22 = r20 * d0 * r20 + r21 * d1 * r21 + r22 * d2 * r22;
        return (a00, a01, a02, a11, a12, a22);
    }

    [Fact]
    public unsafe void TurnedPartsMatchJoltsOwnCompound()
    {
        using var w = new TestWorld();
        IntPtr a = Box(1f, 2f, 3f), b = Box(2f, 0.5f, 1f);
        Quaternion qa = Quaternion.Normalize(new Quaternion(0.3f, -0.5f, 0.2f, 0.7f)), qb = Quaternion.Normalize(new Quaternion(-0.6f, 0.1f, 0.4f, 0.5f));
        CompoundPart[] parts = [Part(a, new Vector3(1f, 2f, -1f), qa), Part(b, new Vector3(-2f, 0.5f, 3f), qb)];
        BodyShape jolt = CompoundBuilder.Build(parts);
        float mass; Mat44 m;
        JoltPhysics.Shape_GetMassProperties(jolt.Root, &mass, &m);
        BodyInertia r = BodyInertia.Compute(parts, mass);
        CentreApprox(r.CenterOfMass, JoltPhysics.Shape_GetCenterOfMass(jolt.Root).ToNumerics(), 1e-3f, "centre");
        // Resistance to turning about a direction: d^T I d, from Jolt's matrix and from our principal axes.
        foreach (Vector3 d in new[] { Vector3.UnitX, Vector3.UnitY, Vector3.UnitZ, Vector3.Normalize(new(1, 2, 3)), Vector3.Normalize(new(-2, 1, 1)) })
        {
            float expected = Vector3.Dot(d, new Vector3(m.M_0 * d.X + m.M_4 * d.Y + m.M_8 * d.Z, m.M_1 * d.X + m.M_5 * d.Y + m.M_9 * d.Z, m.M_2 * d.X + m.M_6 * d.Y + m.M_10 * d.Z));
            Vector3 own = Vector3.Transform(d, Quaternion.Conjugate(r.Rotation));
            RelApprox(Vector3.Dot(own * own, r.Diagonal), expected, 0.001f, $"inertia about {d}");
        }
    }

    [Fact]
    public void SingleBoxInertiaAndIdentityRotation()
    {
        using var w = new TestWorld();
        IntPtr shape = Box(2f, 4f, 6f);
        try
        {
            float mass = 12f;
            BodyInertia r = BodyInertia.Compute(new[] { Part(shape, Vector3.Zero) }, mass);
            CentreApprox(r.CenterOfMass, Vector3.Zero, 1e-3f, "centre");
            float ix = mass / 12f * (4f * 4f + 6f * 6f);
            float iy = mass / 12f * (2f * 2f + 6f * 6f);
            float iz = mass / 12f * (2f * 2f + 4f * 4f);
            RelApprox(r.Diagonal.X, ix, 0.02f, "Ix");
            RelApprox(r.Diagonal.Y, iy, 0.02f, "Iy");
            RelApprox(r.Diagonal.Z, iz, 0.02f, "Iz");
            Assert.Equal(Quaternion.Identity, r.Rotation);
        }
        finally { JoltPhysics.Shape_Release(shape); }
    }

    [Fact]
    public void TwoUnitBoxesParallelAxis()
    {
        using var w = new TestWorld();
        IntPtr a = Box(1f, 1f, 1f);
        IntPtr b = Box(1f, 1f, 1f);
        try
        {
            float mass = 10f;
            var parts = new[]
            {
                Part(a, new Vector3(-2f, 0f, 0f)),
                Part(b, new Vector3(2f, 0f, 0f)),
            };
            BodyInertia r = BodyInertia.Compute(parts, mass);
            CentreApprox(r.CenterOfMass, Vector3.Zero, 1e-3f, "centre");

            float each = mass / 2f;
            float own = each / 12f * (1f + 1f);
            float expectedX = 2f * own;
            float expectedY = 2f * (own + each * 4f);
            float expectedZ = 2f * (own + each * 4f);
            RelApprox(r.Diagonal.X, expectedX, 0.05f, "Ix");
            RelApprox(r.Diagonal.Y, expectedY, 0.05f, "Iy");
            RelApprox(r.Diagonal.Z, expectedZ, 0.05f, "Iz");
            Assert.Equal(Quaternion.Identity, r.Rotation);
        }
        finally { JoltPhysics.Shape_Release(a); JoltPhysics.Shape_Release(b); }
    }

    [Fact]
    public void RotatedBoxKeepsDiagonalAndRebuilds()
    {
        using var w = new TestWorld();
        IntPtr shape = Box(2f, 4f, 6f);
        try
        {
            float mass = 12f;
            float ix = mass / 12f * (4f * 4f + 6f * 6f);
            float iy = mass / 12f * (2f * 2f + 6f * 6f);
            float iz = mass / 12f * (2f * 2f + 4f * 4f);

            BodyInertia plain = BodyInertia.Compute(new[] { Part(shape, Vector3.Zero) }, mass);
            BodyInertia rotated = BodyInertia.Compute(new[] { Part(shape, Vector3.Zero, RotZ(30f)) }, mass);

            CentreApprox(rotated.CenterOfMass, Vector3.Zero, 1e-3f, "centre");
            RelApprox(rotated.Diagonal.X, ix, 0.02f, "rotated Ix");
            RelApprox(rotated.Diagonal.Y, iy, 0.02f, "rotated Iy");
            RelApprox(rotated.Diagonal.Z, iz, 0.02f, "rotated Iz");
            RelApprox(rotated.Diagonal.X, plain.Diagonal.X, 0.02f, "Ix unchanged");
            RelApprox(rotated.Diagonal.Y, plain.Diagonal.Y, 0.02f, "Iy unchanged");
            RelApprox(rotated.Diagonal.Z, plain.Diagonal.Z, 0.02f, "Iz unchanged");

            // Rebuild R diag R^T and compare with the tensor of the unrotated box rotated by 30 degrees about Z.
            double th = 30.0 * Math.PI / 180.0;
            double c = Math.Cos(th), s = Math.Sin(th);
            double ex00 = c * c * ix + s * s * iy;
            double ex01 = c * s * (ix - iy);
            var rebuilt = Rebuild(rotated);
            double tol = 0.05 * Math.Max(ix, iy);
            Assert.True(Math.Abs(rebuilt.Item1 - ex00) <= tol, $"rebuilt A00 {rebuilt.Item1} vs {ex00}");
            Assert.True(Math.Abs(rebuilt.Item2 - ex01) <= tol, $"rebuilt A01 {rebuilt.Item2} vs {ex01}");
            Assert.True(Math.Abs(rebuilt.Item4 - (s * s * ix + c * c * iy)) <= tol, $"rebuilt A11 {rebuilt.Item4}");

            // The rotation must actually be turned; identity would be wrong here.
            Assert.NotEqual(Quaternion.Identity, rotated.Rotation);
        }
        finally { JoltPhysics.Shape_Release(shape); }
    }

    [Fact]
    public void CustomCentreShiftsByParallelAxis()
    {
        using var w = new TestWorld();
        IntPtr shape = Box(2f, 4f, 6f);
        try
        {
            float mass = 12f;
            var custom = new Vector3(1f, 0f, 0f);
            BodyInertia natural = BodyInertia.Compute(new[] { Part(shape, Vector3.Zero) }, mass);
            BodyInertia shifted = BodyInertia.Compute(new[] { Part(shape, Vector3.Zero) }, mass, custom);

            CentreApprox(shifted.CenterOfMass, custom, 1e-6f, "custom centre");
            // About x+1: Ix unchanged (d along x), Iy and Iz gain m*1^2.
            Approx(shifted.Diagonal.X, natural.Diagonal.X, MathF.Max(1e-3f, natural.Diagonal.X * 0.02f), "Ix");
            Approx(shifted.Diagonal.Y, natural.Diagonal.Y + mass, MathF.Max(1e-3f, natural.Diagonal.Y * 0.02f), "Iy + m");
            Approx(shifted.Diagonal.Z, natural.Diagonal.Z + mass, MathF.Max(1e-3f, natural.Diagonal.Z * 0.02f), "Iz + m");

            // A centre off every axis also shifts, and the returned centre is the given one.
            var diagCentre = new Vector3(1f, 2f, 3f);
            BodyInertia shifted2 = BodyInertia.Compute(new[] { Part(shape, Vector3.Zero) }, mass, diagCentre);
            CentreApprox(shifted2.CenterOfMass, diagCentre, 1e-6f, "diag centre");
            var rebuilt = Rebuild(shifted2);
            double scale = Math.Max(Math.Abs(rebuilt.Item1), Math.Max(Math.Abs(rebuilt.Item4), Math.Abs(rebuilt.Item6)));
            Assert.True(scale > natural.Diagonal.X, "inertia should grow away from the centre");
        }
        finally { JoltPhysics.Shape_Release(shape); }
    }

    [Fact]
    public void BigAndSmallBoxCentreWeightedByVolume()
    {
        using var w = new TestWorld();
        IntPtr big = Box(2f, 1f, 1f);
        IntPtr small = Box(1f, 1f, 1f);
        try
        {
            var parts = new[]
            {
                Part(big, new Vector3(0f, 0f, 0f)),
                Part(small, new Vector3(3f, 0f, 0f)),
            };
            BodyInertia r = BodyInertia.Compute(parts, 9f);
            // Volumes 2 and 1: centre at (2*0 + 1*3)/3 = 1.
            CentreApprox(r.CenterOfMass, new Vector3(1f, 0f, 0f), 2e-3f, "centre");
            Assert.True(r.Diagonal.X > 0f && r.Diagonal.Y > 0f && r.Diagonal.Z > 0f, "diagonal must be positive");
        }
        finally { JoltPhysics.Shape_Release(big); JoltPhysics.Shape_Release(small); }
    }

    [Fact]
    public void HullFarFromOrigin()
    {
        using var w = new TestWorld();
        // Cube corners around (10, 0, 0): the hull's own centre is far from its origin.
        Vector3[] corners =
        {
            new(9f, -1f, -1f), new(11f, -1f, -1f), new(11f, 1f, -1f), new(9f, 1f, -1f),
            new(9f, -1f, 1f), new(11f, -1f, 1f), new(11f, 1f, 1f), new(9f, 1f, 1f),
        };
        IntPtr hull = MeshShapes.ConvexHull(corners, Vector3.One);
        try
        {
            float mass = 8f;
            BodyInertia r = BodyInertia.Compute(new[] { Part(hull, Vector3.Zero) }, mass);
            CentreApprox(r.CenterOfMass, new Vector3(10f, 0f, 0f), 2e-3f, "centre");

            float expected = mass / 12f * (2f * 2f + 2f * 2f);
            RelApprox(r.Diagonal.X, expected, 0.05f, "Ix");
            RelApprox(r.Diagonal.Y, expected, 0.05f, "Iy");
            RelApprox(r.Diagonal.Z, expected, 0.05f, "Iz");
        }
        finally { JoltPhysics.Shape_Release(hull); }
    }

    [Fact]
    public void TriangleMeshUsesBoundsBox()
    {
        using var w = new TestWorld();
        Vector3[] vertices =
        {
            new(-1f, 0f, -1f), new(1f, 0f, -1f), new(1f, 0f, 1f), new(-1f, 0f, 1f),
        };
        int[] indices = { 0, 2, 1, 0, 3, 2 };
        IntPtr mesh = MeshShapes.Mesh(vertices, indices, Vector3.One);
        try
        {
            float volume = JoltPhysics.Shape_GetVolume(mesh);
            Assert.True(volume == 0f || float.IsNaN(volume), $"mesh volume {volume} should be zero/NaN for this test");

            float mass = 6f;
            BodyInertia r = BodyInertia.Compute(new[] { Part(mesh, Vector3.Zero) }, mass);
            CentreApprox(r.CenterOfMass, Vector3.Zero, 2e-3f, "centre");

            // Bounds of the quad are 2 x 0.04 x 2 (Jolt pads by the convex radius).
            // Treated as a solid box of that size, the diagonal is (Iy, Ix, Iz) with clamped zeros.
            float ix = mass / 12f * (0.04f * 0.04f + 2f * 2f);
            float iy = mass / 12f * (2f * 2f + 2f * 2f);
            RelApprox(r.Diagonal.X, ix, 0.05f, "Ix");
            RelApprox(r.Diagonal.Y, iy, 0.05f, "Iy");
            RelApprox(r.Diagonal.Z, ix, 0.05f, "Iz");
            Assert.True(r.Diagonal.X >= 1e-7f && r.Diagonal.Y >= 1e-7f && r.Diagonal.Z >= 1e-7f, "clamped diagonal");
        }
        finally { JoltPhysics.Shape_Release(mesh); }
    }

    [Fact]
    public void EmptyInput()
    {
        using var w = new TestWorld();
        BodyInertia r = BodyInertia.Compute(ReadOnlySpan<CompoundPart>.Empty, 5f);
        Assert.Equal(Vector3.Zero, r.CenterOfMass);
        Assert.Equal(new Vector3(1f, 1f, 1f), r.Diagonal);
        Assert.Equal(Quaternion.Identity, r.Rotation);

        var given = new Vector3(1f, 2f, 3f);
        BodyInertia r2 = BodyInertia.Compute(new CompoundPart[0], 5f, given);
        Assert.Equal(given, r2.CenterOfMass);
        Assert.Equal(new Vector3(1f, 1f, 1f), r2.Diagonal);
        Assert.Equal(Quaternion.Identity, r2.Rotation);
    }

    [Fact]
    public void NoAllocationInManyCalls()
    {
        using var w = new TestWorld();
        IntPtr shape = Box(2f, 4f, 6f);
        try
        {
            var parts = new[] { Part(shape, new Vector3(1f, 0f, 0f), RotZ(30f)) };
            for (int i = 0; i < 1000; i++)
                _ = BodyInertia.Compute(parts, 12f);
            GC.Collect();

            long allocated = Allocations.Steady(() =>
            {
                for (int i = 0; i < 1000; i++)
                    _ = BodyInertia.Compute(parts, 12f);
            });
            Assert.Equal(0, allocated);
        }
        finally { JoltPhysics.Shape_Release(shape); }
    }
}
