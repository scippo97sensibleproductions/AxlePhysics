using System; using System.Numerics; using Evergine.Bindings.JoltPhysics; using Xunit;
namespace AxlePhysics.Tests;
public class SolverStepsTests
{
    static (uint Velocity, uint Position) StepsOf(TestWorld w, BodyId b)
    {
        IntPtr lockPtr = JoltPhysics.BodyLockInterface_LockRead(w.Context.Locks, b.Value);
        try
        {
            IntPtr body = JoltPhysics.BodyLockRead_GetBody(lockPtr);
            IntPtr props = JoltPhysics.Body_GetMotionProperties(body);
            return (JoltPhysics.MotionProperties_GetNumVelocityStepsOverride(props),
                JoltPhysics.MotionProperties_GetNumPositionStepsOverride(props));
        }
        finally { JoltPhysics.BodyLockInterface_UnlockRead(w.Context.Locks, lockPtr); }
    }

    [Fact] public void StepsReadBackFromJolt()
    {
        using var w = new TestWorld();
        var b = w.Box(new(1), new(1, 1, 1), new(2), BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        mass.SetSolverSteps(b, 20, 12);
        Assert.Equal((20u, 12u), StepsOf(w, b));
        mass.SetSolverSteps(b, 0, 0);
        Assert.Equal((0u, 0u), StepsOf(w, b));
        mass.SetSolverSteps(b, -5, 999);
        Assert.Equal((0u, 255u), StepsOf(w, b));
    }

    [Fact] public void StaticBodyThrows()
    {
        using var w = new TestWorld();
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Static);
        Assert.Throws<InvalidOperationException>(() => new BodyMass(w.Context).SetSolverSteps(b, 1, 1));
        Assert.Throws<InvalidOperationException>(() => new BodyMass(w.Context).SetAllowSleep(b, false));
    }

    [Fact] public void AllowSleepReadsBackAndWakes()
    {
        using var w = new TestWorld();
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        mass.SetMass(b, 1f);
        JoltPhysics.BodyInterface_DeactivateBody(w.Context.Bodies, b.Value);
        Assert.False(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, b.Value));
        mass.SetAllowSleep(b, false);
        IntPtr lockPtr = JoltPhysics.BodyLockInterface_LockWrite(w.Context.Locks, b.Value);
        try
        {
            IntPtr body = JoltPhysics.BodyLockWrite_GetBody(lockPtr);
            Assert.Equal(0, JoltPhysics.Body_GetAllowSleeping(body));
        }
        finally { JoltPhysics.BodyLockInterface_UnlockWrite(w.Context.Locks, lockPtr); }
        Assert.True(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, b.Value));
        mass.SetAllowSleep(b, true);
        lockPtr = JoltPhysics.BodyLockInterface_LockWrite(w.Context.Locks, b.Value);
        try
        {
            IntPtr body = JoltPhysics.BodyLockWrite_GetBody(lockPtr);
            Assert.Equal(1, JoltPhysics.Body_GetAllowSleeping(body));
        }
        finally { JoltPhysics.BodyLockInterface_UnlockWrite(w.Context.Locks, lockPtr); }
    }

    static float StackSink(int velocitySteps, int positionSteps)
    {
        using var w = new TestWorld();
        w.Box(new(0xFFFFFFFFu), new(50, 0.5f, 50), new(0, -0.5f, 0), BodyKind.Static);
        var mass = new BodyMass(w.Context);
        BodyId bottom = default;
        for (int i = 1; i <= 4; i++)
        {
            var b = w.Box(new((uint)i), new(0.5f, 0.25f, 0.5f), new(0, 0.25f + 0.5f * (i - 1), 0), BodyKind.Dynamic);
            if (i == 1) bottom = b;
            mass.SetMass(b, 10f);
            mass.SetSolverSteps(b, velocitySteps, positionSteps);
        }
        w.Step(100);
        return 0.25f - w.PositionOf(bottom).Y;
    }

    [Fact] public void MoreStepsDoNotWorsenAStack()
    {
        float plain = StackSink(0, 0);
        float boosted = StackSink(25, 25);
        Assert.True(boosted <= plain + 1e-3f, $"sink at default steps {plain}, with more steps {boosted}");
    }
}
