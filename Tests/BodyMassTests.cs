using System; using System.Numerics; using Evergine.Bindings.JoltPhysics; using Xunit;
namespace AxlePhysics.Tests;
public class BodyMassTests
{
    static Vector3 VelocityOf(TestWorld w, BodyId b) => JoltPhysics.BodyInterface_GetLinearVelocity(w.Context.Bodies, b.Value).ToNumerics();
    static Vector3 AngularVelocityOf(TestWorld w, BodyId b) => JoltPhysics.BodyInterface_GetAngularVelocity(w.Context.Bodies, b.Value).ToNumerics();
    static Quaternion RotationOf(TestWorld w, BodyId b) => JoltPhysics.BodyInterface_GetRotation(w.Context.Bodies, b.Value).ToNumerics();
    static void NoGravity(TestWorld w) => JoltPhysics.PhysicsSystem_SetGravity(w.Context.System, new Vec3());
    static void StepHolding(TestWorld w, BodyMass mass, int times) { for (int i = 0; i < times; i++) { mass.HoldFrozenAxes(); w.Step(1); } }
    static Vector3 Rotate(Quaternion q, Vector3 v) => Vector3.Transform(v, q);

    static void AssertIdentityRotation(TestWorld w, BodyId b)
    {
        Quaternion q = RotationOf(w, b);
        Vector3 axisStuff = new Vector3(q.X, q.Y, q.Z);
        Assert.True(axisStuff.Length() < 1e-4f, $"rotation xyz = ({q.X},{q.Y},{q.Z},{q.W})");
        Assert.True(MathF.Abs(q.W) > 0.9999f, $"rotation w = {q.W}");
    }

    [Fact] public void MassReadsBack()
    {
        using var w = new TestWorld();
        var b = w.Ball(new(1), 0.5f, default);
        var mass = new BodyMass(w.Context);
        mass.SetMass(b, 42f);
        Assert.Equal(42f, mass.GetMass(b), precision: 5);
    }

    [Fact] public void MassChangesImpulseSpeed()
    {
        float vLight, vHeavy;
        using (var w1 = new TestWorld())
        {
            var light = w1.Ball(new(1), 0.5f, default);
            new BodyMass(w1.Context).SetMass(light, 1f);
            JoltPhysics.BodyInterface_AddImpulse(w1.Context.Bodies, light.Value, new Vec3 { X = 10f });
            w1.Step(1);
            vLight = VelocityOf(w1, light).X;
        }
        using (var w2 = new TestWorld())
        {
            var heavy = w2.Ball(new(1), 0.5f, default);
            new BodyMass(w2.Context).SetMass(heavy, 100f);
            JoltPhysics.BodyInterface_AddImpulse(w2.Context.Bodies, heavy.Value, new Vec3 { X = 10f });
            w2.Step(1);
            vHeavy = VelocityOf(w2, heavy).X;
        }
        Assert.True(vLight > vHeavy * 50f, $"mass 1 speed {vLight}, mass 100 speed {vHeavy}");
    }

    [Fact] public void DampingMatchesLinearFormula()
    {
        using var w = new TestWorld();
        NoGravity(w);
        var b = w.Ball(new(1), 0.5f, default);
        var mass = new BodyMass(w.Context);
        mass.SetMass(b, 1f);
        mass.SetDamping(b, 0.5f, 0f);
        JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, b.Value, new Vec3 { X = 10f });
        float dt = 0.02f;
        w.Step(10);
        float expected = 10f * (float)Math.Pow(1f - 0.5f * dt, 10);
        float actual = VelocityOf(w, b).X;
        Assert.InRange(actual, expected * 0.99f, expected * 1.01f);
    }

    [Fact] public void FrozenXStaysAtZeroUnderSidewaysImpulse()
    {
        using var w = new TestWorld();
        NoGravity(w);
        var b = w.Ball(new(1), 0.5f, default);
        new BodyMass(w.Context).SetFrozenAxes(b, FrozenAxes.MoveX);
        JoltPhysics.BodyInterface_AddImpulse(w.Context.Bodies, b.Value, new Vec3 { X = 10f, Y = 3f });
        w.Step(20);
        Assert.Equal(0f, w.PositionOf(b).X, precision: 6);
        Assert.True(w.PositionOf(b).Y > 0f);
    }

    [Fact] public void FrozenRotationDoesNotTurn()
    {
        using var w = new TestWorld();
        NoGravity(w);
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, b.Value);
        mass.SetFrozenAxes(b, FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ);
        JoltPhysics.BodyInterface_AddAngularImpulse(w.Context.Bodies, b.Value, new Vec3 { X = 5f, Y = 5f, Z = 5f });
        StepHolding(w, mass, 20);
        AssertIdentityRotation(w, b);
    }

    [Fact] public void FrozenRotationBoxDoesNotTurnWithDirectAngularVelocity()
    {
        using var w = new TestWorld();
        NoGravity(w);
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, b.Value);
        mass.SetFrozenAxes(b, FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ);
        JoltPhysics.BodyInterface_SetAngularVelocity(w.Context.Bodies, b.Value, new Vec3 { X = 3f, Y = 2f, Z = 1f });
        StepHolding(w, mass, 20);
        AssertIdentityRotation(w, b);
    }

    [Fact] public void AllAxesFrozenBodyDoesNotMoveOrTurn()
    {
        using var w = new TestWorld();
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        mass.SetMass(b, 5f);
        mass.SetFrozenAxes(b, FrozenAxes.MoveX | FrozenAxes.MoveY | FrozenAxes.MoveZ | FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ);
        Vector3 start = w.PositionOf(b);
        JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, b.Value);
        JoltPhysics.BodyInterface_AddImpulse(w.Context.Bodies, b.Value, new Vec3 { X = 10f, Y = 10f, Z = 10f });
        JoltPhysics.BodyInterface_AddAngularImpulse(w.Context.Bodies, b.Value, new Vec3 { X = 10f, Y = 10f, Z = 10f });
        JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, b.Value, new Vec3 { X = 1f, Y = 1f, Z = 1f });
        JoltPhysics.BodyInterface_SetAngularVelocity(w.Context.Bodies, b.Value, new Vec3 { X = 1f, Y = 1f, Z = 1f });
        StepHolding(w, mass, 50);
        Vector3 moved = w.PositionOf(b) - start;
        Assert.True(moved.Length() < 1e-4f, $"moved by {moved}");
        AssertIdentityRotation(w, b);
    }

    [Fact] public void ZeroInertiaComponentStaysLockedAfterSetMassAndUnfreeze()
    {
        using var w = new TestWorld();
        NoGravity(w);
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        mass.SetInertia(b, new Vector3(0f, 1f, 1f), Quaternion.Identity);
        mass.SetMass(b, 3f);
        mass.SetFrozenAxes(b, FrozenAxes.None);
        JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, b.Value);
        Vector3 axisX = Rotate(RotationOf(w, b), Vector3.UnitX);
        for (int i = 0; i < 20; i++)
        {
            // Torque about the body's own locked axis only. If the 0 had been
            // replaced by a tiny inertia, the body would spin about that axis.
            Vector3 torque = axisX * 50f;
            JoltPhysics.BodyInterface_AddTorque(w.Context.Bodies, b.Value, new Vec3 { X = torque.X, Y = torque.Y, Z = torque.Z });
            w.Step(1);
        }
        Quaternion q = RotationOf(w, b);
        Vector3 turnedAboutLockedAxis = Rotate(q, axisX) - axisX;
        Assert.True(turnedAboutLockedAxis.Length() < 1e-4f, $"body turned about its locked axis by {turnedAboutLockedAxis}, rotation = ({q.X},{q.Y},{q.Z},{q.W})");
        Vector3 omega = AngularVelocityOf(w, b);
        Assert.True(MathF.Abs(Vector3.Dot(omega, axisX)) < 1e-4f, $"body-local angular velocity about locked axis = {Vector3.Dot(omega, axisX)}");
    }

    [Fact] public void SetFrozenAxesWithoutSetMassKeepsCurrentMass()
    {
        using var w = new TestWorld();
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        float before = mass.GetMass(b);
        Assert.True(before > 0f, $"current mass before freeze = {before}");
        mass.SetFrozenAxes(b, FrozenAxes.MoveX);
        float after = mass.GetMass(b);
        Assert.True(MathF.Abs(after - before) < 1e-3f, $"mass before {before}, after {after}");
    }

    [Fact] public unsafe void DestroyedBodyLeavesFrozenHoldList()
    {
        using var w = new TestWorld();
        NoGravity(w);
        BodyCreationSettings s = default; JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = JoltPhysics.BoxShape_Create(new Vec3 { X = 1f, Y = 1f, Z = 1f }, 0.02f);
        s.Position = default; s.MotionType = MotionType.Dynamic;
        s.ObjectLayer = LayerMatrix.ObjectLayer(0, true); s.AllowDynamicOrKinematic = 1;
        uint raw = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, raw, Activation.Activate);
        var b = new BodyId(raw);
        var other = w.Box(new(2), new(1, 1, 1), new Vector3(10, 0, 0), BodyKind.Dynamic);
        var mass = new BodyMass(w.Context);
        mass.SetFrozenAxes(b, FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ);
        mass.SetFrozenAxes(other, FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ);
        JoltPhysics.BodyInterface_RemoveBody(w.Context.Bodies, b.Value);
        JoltPhysics.BodyInterface_DestroyBody(w.Context.Bodies, b.Value);
        mass.HoldFrozenAxes();
        w.Step(1);
        JoltPhysics.BodyInterface_SetAngularVelocity(w.Context.Bodies, other.Value, new Vec3 { X = 2f });
        mass.HoldFrozenAxes();
        w.Step(1);
        AssertIdentityRotation(w, other);
    }

    [Fact] public void SetMassAfterFrozenKeepsFreeze()
    {
        using var w = new TestWorld();
        NoGravity(w);
        var b = w.Ball(new(1), 0.5f, default);
        var mass = new BodyMass(w.Context);
        mass.SetFrozenAxes(b, FrozenAxes.MoveX);
        mass.SetMass(b, 7f);
        JoltPhysics.BodyInterface_AddImpulse(w.Context.Bodies, b.Value, new Vec3 { X = 10f });
        w.Step(20);
        Assert.Equal(0f, w.PositionOf(b).X, precision: 6);
        Assert.Equal(7f, mass.GetMass(b), precision: 5);
    }

    [Fact] public void StaticBodyThrows()
    {
        using var w = new TestWorld();
        var b = w.Box(new(1), new(1, 1, 1), default, BodyKind.Static);
        var mass = new BodyMass(w.Context);
        Assert.Throws<InvalidOperationException>(() => mass.SetMass(b, 1f));
        Assert.Throws<InvalidOperationException>(() => mass.SetFrozenAxes(b, FrozenAxes.MoveX));
    }
}
