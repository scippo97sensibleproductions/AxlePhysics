using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Unity force-mode velocity changes, applied once per step via flush.</summary>
public sealed unsafe class ForceAccumulatorTests
{
    const float Dt = 0.02f;
    static readonly Vector3 X = new(1, 0, 0);
    static readonly Vector3 Up = new(0, 1, 0);

    static (TestWorld world, BodyId body, float mass) BallWorld(Vector3 at)
    {
        var w = new TestWorld();
        JoltPhysics.PhysicsSystem_SetGravity(w.Context.System, Vector3.Zero.ToVec3());
        BodyId b = w.Ball(new ColliderId(1), 0.5f, at);
        IntPtr shape = JoltPhysics.BodyInterface_GetShape(w.Context.Bodies, b.Value);
        float m; Mat44 inertia;
        JoltPhysics.Shape_GetMassProperties(shape, &m, &inertia);
        // Jolt bodies default to 0.05 linear/angular damping; zero it here so one step shows the exact velocity change.
        IntPtr lk = JoltPhysics.BodyLockInterface_LockWrite(w.Context.Locks, b.Value);
        IntPtr props = JoltPhysics.Body_GetMotionProperties(JoltPhysics.BodyLockWrite_GetBody(lk));
        JoltPhysics.MotionProperties_SetLinearDamping(props, 0f);
        JoltPhysics.MotionProperties_SetAngularDamping(props, 0f);
        JoltPhysics.BodyLockInterface_UnlockWrite(w.Context.Locks, lk);
        return (w, b, m);
    }
    static Vector3 Vel(TestWorld w, BodyId b) => JoltPhysics.BodyInterface_GetLinearVelocity(w.Context.Bodies, b.Value).ToNumerics();
    static Vector3 AngVel(TestWorld w, BodyId b) => JoltPhysics.BodyInterface_GetAngularVelocity(w.Context.Bodies, b.Value).ToNumerics();
    static void Approx(Vector3 actual, Vector3 expected, float tol = 1e-3f)
        => Assert.True(MathF.Abs(actual.X - expected.X) <= tol && MathF.Abs(actual.Y - expected.Y) <= tol && MathF.Abs(actual.Z - expected.Z) <= tol,
            $"expected {expected}, got {actual}");

    [Fact]
    public void ForceMode_GivesDocumentedVelocity()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.Force, m, Dt);
            fa.Flush(); w.Step();
            Approx(Vel(w, b), X * (10f * Dt / m));
        }
    }

    [Fact]
    public void AccelerationMode_GivesDocumentedVelocity()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.Acceleration, m, Dt);
            fa.Flush(); w.Step();
            Approx(Vel(w, b), X * (10f * Dt));
        }
    }

    [Fact]
    public void ImpulseMode_GivesDocumentedVelocity()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.Impulse, m, Dt);
            fa.Flush(); w.Step();
            Approx(Vel(w, b), X * (10f / m));
        }
    }

    [Fact]
    public void VelocityChangeMode_GivesDocumentedVelocity()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.VelocityChange, m, Dt);
            fa.Flush(); w.Step();
            Approx(Vel(w, b), X * 10f);
        }
    }

    [Fact]
    public void TorqueModes_GiveDocumentedAngularVelocity()
    {
        // Force: angular accel = torque/inertia -> dv = torque*dt/I ; here check VelocityChange torque is exact.
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddTorque(b, Up * 3f, ForceKind.VelocityChange, Dt);
            fa.Flush(); w.Step();
            Approx(AngVel(w, b), Up * 3f);
        }
    }

    [Fact]
    public void ForceAtPointLeftOfCentre_SpinsBodyTheRightWay()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            // Push +X at a point left of centre (-X side): r = (-1,0,0), F=(10,0,0)
            // torque = r x F = (-1,0,0)x(10,0,0) = 0 -> use offset in Y instead:
            // point above centre, force +X -> torque = (0,1,0)x(10,0,0) = (0,0,-10) -> spins about -Z.
            fa.AddForceAtPosition(b, X * 10f, new Vector3(0, 1, 0), ForceKind.Force, m, Dt);
            fa.Flush(); w.Step();
            Vector3 av = AngVel(w, b);
            Assert.True(av.Z < -0.001f, $"expected negative Z angular velocity, got {av}");
            Approx(Vel(w, b), X * (10f * Dt / m), 1e-2f);
        }
    }

    [Fact]
    public void TwoAddsInOneStep_SumUp()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 4f, ForceKind.VelocityChange, m, Dt);
            fa.AddForce(b, X * 6f, ForceKind.VelocityChange, m, Dt);
            fa.AddForce(b, Up * 2f, ForceKind.VelocityChange, m, Dt);
            fa.Flush(); w.Step();
            Approx(Vel(w, b), new Vector3(10, 2, 0));
        }
    }

    [Fact]
    public void NothingIsAppliedTwice()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.VelocityChange, m, Dt);
            fa.Flush(); w.Step();
            Vector3 v1 = Vel(w, b);
            fa.Flush(); w.Step();
            Approx(Vel(w, b), v1);
            Assert.Equal(Vector3.Zero, fa.GetForce(b, m, Dt));
        }
    }

    [Fact]
    public void GetForce_ReportsTheSum_AsForce()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.Force, m, Dt);
            fa.AddForce(b, X * 5f, ForceKind.VelocityChange, m, Dt);
            Approx(fa.GetForce(b, m, Dt), X * (10f + 5f * m / Dt), 1e-2f);
        }
    }

    [Fact]
    public void SleepingBody_Wakes()
    {
        var (w, b, m) = BallWorld(Vector3.Zero);
        using (w)
        {
            JoltPhysics.BodyInterface_DeactivateBody(w.Context.Bodies, b.Value);
            Assert.False(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, b.Value));
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.VelocityChange, m, Dt);
            fa.Flush();
            Assert.True(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, b.Value));
            w.Step();
            Approx(Vel(w, b), X * 10f);
        }
    }

    [Fact]
    public void KinematicBody_IsUnaffected()
    {
        var w = new TestWorld();
        using (w)
        {
            JoltPhysics.PhysicsSystem_SetGravity(w.Context.System, Vector3.Zero.ToVec3());
            BodyId b = w.Box(new ColliderId(1), new Vector3(0.5f), Vector3.Zero, BodyKind.Kinematic);
            IntPtr shape = JoltPhysics.BodyInterface_GetShape(w.Context.Bodies, b.Value);
            float m; Mat44 inertia;
            JoltPhysics.Shape_GetMassProperties(shape, &m, &inertia);
            var fa = new ForceAccumulator(w.Context);
            fa.AddForce(b, X * 10f, ForceKind.VelocityChange, m, Dt);
            fa.AddTorque(b, Up * 3f, ForceKind.VelocityChange, Dt);
            fa.Flush(); w.Step();
            Assert.Equal(Vector3.Zero, Vel(w, b));
            Assert.Equal(Vector3.Zero, AngVel(w, b));
        }
    }
}
