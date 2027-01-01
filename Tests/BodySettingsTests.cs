using System;
using System.Collections.Generic;
using System.Numerics;
using System.Reflection;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

public sealed unsafe class BodySettingsTests
{
    struct Props
    {
        public AllowedDOFs Allowed;
        public float InvMass;
        public Vector3 InvInertia;
        public Quaternion InertiaRotation;
        public float LinearDamping, AngularDamping, GravityFactor, MaxLinearVelocity, MaxAngularVelocity;
        public uint VelocitySteps, PositionSteps;
        public bool AllowSleep, Active;
    }

    sealed class TrackedState
    {
        public BodyId Id;
        public bool Alive;
        public FrozenAxes Frozen;
    }

    static Vector3 VelocityOf(TestWorld w, BodyId b)
        => JoltPhysics.BodyInterface_GetLinearVelocity(w.Context.Bodies, b.Value).ToNumerics();
    static Vector3 AngularVelocityOf(TestWorld w, BodyId b)
        => JoltPhysics.BodyInterface_GetAngularVelocity(w.Context.Bodies, b.Value).ToNumerics();
    static Quaternion RotationOf(TestWorld w, BodyId b)
        => JoltPhysics.BodyInterface_GetRotation(w.Context.Bodies, b.Value).ToNumerics();

    static void Close(float expected, float actual, string what)
        => Assert.True(MathF.Abs(expected - actual) <= 1e-4f * MathF.Max(1f, MathF.Abs(expected)), $"{what}: expected {expected}, got {actual}");

    static Props ReadProps(TestWorld w, BodyId b)
    {
        IntPtr lockPtr = JoltPhysics.BodyLockInterface_LockRead(w.Context.Locks, b.Value);
        try
        {
            IntPtr body = JoltPhysics.BodyLockRead_GetBody(lockPtr);
            Assert.NotEqual(IntPtr.Zero, body);
            IntPtr props = JoltPhysics.Body_GetMotionProperties(body);
            Vec3 invDiag;
            JoltPhysics.MotionProperties_GetInverseInertiaDiagonal(props, &invDiag);
            Quat rot;
            JoltPhysics.MotionProperties_GetInertiaRotation(props, &rot);
            return new Props
            {
                Allowed = JoltPhysics.MotionProperties_GetAllowedDOFs(props),
                InvMass = JoltPhysics.MotionProperties_GetInverseMass(props),
                InvInertia = invDiag.ToNumerics(),
                InertiaRotation = rot.ToNumerics(),
                LinearDamping = JoltPhysics.MotionProperties_GetLinearDamping(props),
                AngularDamping = JoltPhysics.MotionProperties_GetAngularDamping(props),
                GravityFactor = JoltPhysics.MotionProperties_GetGravityFactor(props),
                MaxLinearVelocity = JoltPhysics.MotionProperties_GetMaxLinearVelocity(props),
                MaxAngularVelocity = JoltPhysics.MotionProperties_GetMaxAngularVelocity(props),
                VelocitySteps = JoltPhysics.MotionProperties_GetNumVelocityStepsOverride(props),
                PositionSteps = JoltPhysics.MotionProperties_GetNumPositionStepsOverride(props),
                AllowSleep = JoltPhysics.Body_GetAllowSleeping(body) != 0,
                Active = JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, b.Value),
            };
        }
        finally { JoltPhysics.BodyLockInterface_UnlockRead(w.Context.Locks, lockPtr); }
    }

    static void AssertPropsEqual(Props a, Props b, string what)
    {
        Assert.Equal(a.Allowed, b.Allowed);
        Assert.Equal(a.VelocitySteps, b.VelocitySteps);
        Assert.Equal(a.PositionSteps, b.PositionSteps);
        Assert.Equal(a.AllowSleep, b.AllowSleep);
        Assert.Equal(a.Active, b.Active);
        Close(a.InvMass, b.InvMass, what + " inverse mass");
        Close(a.InvInertia.X, b.InvInertia.X, what + " inverse inertia X");
        Close(a.InvInertia.Y, b.InvInertia.Y, what + " inverse inertia Y");
        Close(a.InvInertia.Z, b.InvInertia.Z, what + " inverse inertia Z");
        Close(a.InertiaRotation.X, b.InertiaRotation.X, what + " inertia rotation X");
        Close(a.InertiaRotation.Y, b.InertiaRotation.Y, what + " inertia rotation Y");
        Close(a.InertiaRotation.Z, b.InertiaRotation.Z, what + " inertia rotation Z");
        Close(a.InertiaRotation.W, b.InertiaRotation.W, what + " inertia rotation W");
        Close(a.LinearDamping, b.LinearDamping, what + " linear damping");
        Close(a.AngularDamping, b.AngularDamping, what + " angular damping");
        Close(a.GravityFactor, b.GravityFactor, what + " gravity factor");
        Close(a.MaxLinearVelocity, b.MaxLinearVelocity, what + " max linear velocity");
        Close(a.MaxAngularVelocity, b.MaxAngularVelocity, what + " max angular velocity");
    }

    static BodySettings[] Combinations() => new[]
    {
        new BodySettings { Mass = 1f, InertiaDiagonal = new(1f, 1f, 1f), InertiaRotation = Quaternion.Identity,
            LinearDamping = 0f, AngularDamping = 0.05f, GravityFactor = 1f, MaxLinearVelocity = 500f, MaxAngularVelocity = 50f,
            Frozen = FrozenAxes.None, AllowSleep = true, VelocitySteps = 0, PositionSteps = 0 },
        new BodySettings { Mass = 10f, InertiaDiagonal = new(2f, 3f, 4f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 0.5f),
            LinearDamping = 0.5f, AngularDamping = 0.2f, GravityFactor = 0f, MaxLinearVelocity = 20f, MaxAngularVelocity = 10f,
            Frozen = FrozenAxes.MoveX, AllowSleep = true, VelocitySteps = 10, PositionSteps = 5 },
        new BodySettings { Mass = 0.5f, InertiaDiagonal = new(0f, 2f, 2f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, 0.785f),
            LinearDamping = 0.1f, AngularDamping = 0f, GravityFactor = 1f, MaxLinearVelocity = 5f, MaxAngularVelocity = 2f,
            Frozen = FrozenAxes.TurnX | FrozenAxes.TurnZ, AllowSleep = false, VelocitySteps = 0, PositionSteps = 0 },
        new BodySettings { Mass = 3.25f, InertiaDiagonal = new(1.5f, 1.5f, 1.5f), InertiaRotation = Quaternion.Normalize(new Quaternion(0.2f, 0.3f, -0.1f, 0.9f)),
            LinearDamping = 1.2f, AngularDamping = 0.8f, GravityFactor = 0.5f, MaxLinearVelocity = 50f, MaxAngularVelocity = 20f,
            Frozen = FrozenAxes.MoveY | FrozenAxes.TurnY, AllowSleep = true, VelocitySteps = 20, PositionSteps = 2 },
        new BodySettings { Mass = 2f, InertiaDiagonal = new(0.5f, 1f, 1.5f), InertiaRotation = Quaternion.Identity,
            LinearDamping = 0.25f, AngularDamping = 0.25f, GravityFactor = 1f, MaxLinearVelocity = 100f, MaxAngularVelocity = 30f,
            Frozen = FrozenAxes.MoveX | FrozenAxes.MoveY | FrozenAxes.MoveZ | FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ,
            AllowSleep = false, VelocitySteps = 0, PositionSteps = 0 },
        new BodySettings { Mass = 7f, InertiaDiagonal = new(3f, 3f, 3f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 1.2f),
            LinearDamping = 0f, AngularDamping = 1f, GravityFactor = 0f, MaxLinearVelocity = 10f, MaxAngularVelocity = 5f,
            Frozen = FrozenAxes.MoveX | FrozenAxes.MoveY | FrozenAxes.MoveZ, AllowSleep = true, VelocitySteps = 0, PositionSteps = 0 },
        new BodySettings { Mass = 1.5f, InertiaDiagonal = new(0.25f, 0.5f, 1f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, -0.4f),
            LinearDamping = 0.6f, AngularDamping = 0.4f, GravityFactor = 1f, MaxLinearVelocity = 30f, MaxAngularVelocity = 15f,
            Frozen = FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ, AllowSleep = true, VelocitySteps = 0, PositionSteps = 0 },
        new BodySettings { Mass = 4f, InertiaDiagonal = new(1f, 2f, 5f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, -1f),
            LinearDamping = 0.05f, AngularDamping = 0.05f, GravityFactor = 1f, MaxLinearVelocity = 250f, MaxAngularVelocity = 25f,
            Frozen = FrozenAxes.MoveZ | FrozenAxes.TurnX, AllowSleep = false, VelocitySteps = 12, PositionSteps = 8 },
        new BodySettings { Mass = 0.75f, InertiaDiagonal = new(1f, 1f, 2f), InertiaRotation = Quaternion.Normalize(new Quaternion(-0.5f, 0.5f, 0.5f, 0.5f)),
            LinearDamping = 0f, AngularDamping = 0f, GravityFactor = 0f, MaxLinearVelocity = 8f, MaxAngularVelocity = 4f,
            Frozen = FrozenAxes.None, AllowSleep = false, VelocitySteps = 0, PositionSteps = 0 },
        new BodySettings { Mass = 25f, InertiaDiagonal = new(5f, 5f, 5f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitY, -0.75f),
            LinearDamping = 2f, AngularDamping = 3f, GravityFactor = 0.25f, MaxLinearVelocity = 60f, MaxAngularVelocity = 12f,
            Frozen = FrozenAxes.MoveY, AllowSleep = true, VelocitySteps = 40, PositionSteps = 20 },
        new BodySettings { Mass = 0.01f, InertiaDiagonal = new(0.001f, 0.002f, 0.003f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitZ, 0.2f),
            LinearDamping = 0.3f, AngularDamping = 0.1f, GravityFactor = 1f, MaxLinearVelocity = 0.5f, MaxAngularVelocity = 0f,
            Frozen = FrozenAxes.MoveX | FrozenAxes.TurnY, AllowSleep = true, VelocitySteps = 5, PositionSteps = 1 },
        new BodySettings { Mass = 100f, InertiaDiagonal = new(10f, 20f, 30f), InertiaRotation = Quaternion.CreateFromAxisAngle(Vector3.UnitX, 0.9f),
            LinearDamping = 1f, AngularDamping = 1f, GravityFactor = 1f, MaxLinearVelocity = 1000f, MaxAngularVelocity = 100f,
            Frozen = FrozenAxes.MoveY | FrozenAxes.MoveZ | FrozenAxes.TurnY | FrozenAxes.TurnZ, AllowSleep = false, VelocitySteps = 300, PositionSteps = 300 },
    };

    static void ApplyBySetters(TestWorld w, BodyMass mass, BodyId body, BodySettings s)
    {
        mass.SetMass(body, s.Mass);
        mass.SetInertia(body, s.InertiaDiagonal, s.InertiaRotation);
        mass.SetDamping(body, s.LinearDamping, s.AngularDamping);
        mass.SetSolverSteps(body, s.VelocitySteps, s.PositionSteps);
        mass.SetAllowSleep(body, s.AllowSleep);
        mass.SetGravityFactor(body, s.GravityFactor);
        mass.SetFrozenAxes(body, s.Frozen);
        mass.SetMaxAngularVelocity(body, s.MaxAngularVelocity);
        JoltPhysics.BodyInterface_SetMaxLinearVelocity(w.Context.Bodies, body.Value, s.MaxLinearVelocity);
    }

    [Fact]
    public void ApplyMatchesSingleSettersForTwelveCombinationsAndMovesAlike()
    {
        BodySettings[] combos = Combinations();
        Assert.Equal(12, combos.Length);
        for (int i = 0; i < combos.Length; i++)
        {
            using var w = new TestWorld();
            BodySettings s = combos[i];
            BodyId applied = w.Ball(new(1), 0.5f, new Vector3(-200f, 0f, 0f));
            BodyId setters = w.Ball(new(2), 0.5f, new Vector3(200f, 0f, 0f));
            var mass = new BodyMass(w.Context);
            mass.Apply(applied, s);
            ApplyBySetters(w, mass, setters, s);
            AssertPropsEqual(ReadProps(w, applied), ReadProps(w, setters), $"combo {i} state");

            foreach (BodyId body in new[] { applied, setters })
            {
                JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, body.Value);
                JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, body.Value, new Vec3 { X = 2f, Y = 3f, Z = 4f });
                JoltPhysics.BodyInterface_SetAngularVelocity(w.Context.Bodies, body.Value, new Vec3 { X = 1f, Y = 0.5f, Z = 2f });
            }
            Vector3 pa0 = w.PositionOf(applied), pb0 = w.PositionOf(setters);
            for (int step = 0; step < 60; step++)
            {
                mass.HoldFrozenAxes();
                w.Step(1);
            }

            Vector3 pa = w.PositionOf(applied) - pa0, pb = w.PositionOf(setters) - pb0;
            Close(pa.X, pb.X, $"combo {i} move X");
            Close(pa.Y, pb.Y, $"combo {i} move Y");
            Close(pa.Z, pb.Z, $"combo {i} move Z");
            Quaternion ra = RotationOf(w, applied), rb = RotationOf(w, setters);
            Close(ra.X, rb.X, $"combo {i} rotation X");
            Close(ra.Y, rb.Y, $"combo {i} rotation Y");
            Close(ra.Z, rb.Z, $"combo {i} rotation Z");
            Close(ra.W, rb.W, $"combo {i} rotation W");
            Vector3 va = VelocityOf(w, applied), vb = VelocityOf(w, setters);
            Close(va.X, vb.X, $"combo {i} velocity X");
            Close(va.Y, vb.Y, $"combo {i} velocity Y");
            Close(va.Z, vb.Z, $"combo {i} velocity Z");
            Vector3 wa = AngularVelocityOf(w, applied), wb = AngularVelocityOf(w, setters);
            Close(wa.X, wb.X, $"combo {i} angular velocity X");
            Close(wa.Y, wb.Y, $"combo {i} angular velocity Y");
            Close(wa.Z, wb.Z, $"combo {i} angular velocity Z");
        }
    }

    [Fact]
    public void ApplyValidatesLikeTheSettersAndRejectsStaticBodies()
    {
        using var w = new TestWorld();
        BodyId dynamic = w.Ball(new(1), 0.5f, default);
        BodyId staticBody = w.Box(new(2), new(1, 1, 1), default, BodyKind.Static);
        var mass = new BodyMass(w.Context);
        BodySettings valid = new()
        {
            Mass = 1f, InertiaDiagonal = new(1f, 1f, 1f), InertiaRotation = Quaternion.Identity,
            LinearDamping = 0f, AngularDamping = 0f, GravityFactor = 1f, MaxLinearVelocity = 500f, MaxAngularVelocity = 50f,
            Frozen = FrozenAxes.None, AllowSleep = true, VelocitySteps = 0, PositionSteps = 0,
        };
        BodySettings badMass = valid; badMass.Mass = 0f;
        BodySettings negativeMass = valid; negativeMass.Mass = -1f;
        BodySettings nanMass = valid; nanMass.Mass = float.NaN;
        BodySettings badInertia = valid; badInertia.InertiaDiagonal = new Vector3(-1f, 1f, 1f);
        BodySettings nanInertia = valid; nanInertia.InertiaDiagonal = new Vector3(1f, 1f, float.NaN);
        BodySettings badDamping = valid; badDamping.LinearDamping = -0.1f;
        BodySettings badAngularDamping = valid; badAngularDamping.AngularDamping = -0.1f;
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, badMass));
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, negativeMass));
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, nanMass));
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, badInertia));
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, nanInertia));
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, badDamping));
        Assert.Throws<ArgumentOutOfRangeException>(() => mass.Apply(dynamic, badAngularDamping));
        Assert.Throws<InvalidOperationException>(() => mass.Apply(staticBody, valid));
        Assert.Throws<InvalidOperationException>(() => mass.Apply(BodyId.None, valid));
    }

    static BodyId CreateRaw(TestWorld w, IntPtr shape, Vector3 at)
    {
        BodyCreationSettings s = default;
        JoltPhysics.BodyCreationSettings_SetDefault(&s);
        s.Shape = shape;
        s.Position = at.ToRVec3();
        s.MotionType = MotionType.Dynamic;
        s.ObjectLayer = LayerMatrix.ObjectLayer(0, true);
        s.AllowDynamicOrKinematic = 1;
        uint raw = JoltPhysics.BodyInterface_CreateBody(w.Context.Bodies, &s);
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, raw, Activation.Activate);
        return new BodyId(raw);
    }

    static void DestroyRaw(TestWorld w, BodyId id)
    {
        JoltPhysics.BodyInterface_RemoveBody(w.Context.Bodies, id.Value);
        JoltPhysics.BodyInterface_DestroyBody(w.Context.Bodies, id.Value);
    }

    static List<uint> FrozenList(BodyMass mass)
    {
        FieldInfo field = typeof(BodyMass).GetField("_frozenBodies", BindingFlags.NonPublic | BindingFlags.Instance);
        Assert.NotNull(field);
        return Assert.IsType<List<uint>>(field.GetValue(mass));
    }

    static FrozenAxes RandomFrozen(Random rng) => (FrozenAxes)rng.Next(1, 64);

    static void CheckAllFrozenStates(TestWorld w, BodyMass mass, List<TrackedState> tracked)
    {
        var alive = new List<TrackedState>();
        foreach (TrackedState t in tracked)
            if (t.Alive) alive.Add(t);
        int n = alive.Count;
        var preLin = new Vector3[n];
        var preAng = new Vector3[n];
        for (int k = 0; k < n; k++)
        {
            uint id = alive[k].Id.Value;
            JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, id);
            JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, id, new Vec3 { X = 3f, Y = 4f, Z = 5f });
            JoltPhysics.BodyInterface_SetAngularVelocity(w.Context.Bodies, id, new Vec3 { X = 1f, Y = 2f, Z = 3f });
            preLin[k] = VelocityOf(w, alive[k].Id);
            preAng[k] = AngularVelocityOf(w, alive[k].Id);
        }

        mass.HoldFrozenAxes();

        for (int k = 0; k < n; k++)
        {
            TrackedState t = alive[k];
            uint id = t.Id.Value;
            Vector3 lin = VelocityOf(w, t.Id);
            Vector3 ang = AngularVelocityOf(w, t.Id);
            Assert.Equal(t.Frozen.HasFlag(FrozenAxes.MoveX) ? 0f : preLin[k].X, lin.X);
            Assert.Equal(t.Frozen.HasFlag(FrozenAxes.MoveY) ? 0f : preLin[k].Y, lin.Y);
            Assert.Equal(t.Frozen.HasFlag(FrozenAxes.MoveZ) ? 0f : preLin[k].Z, lin.Z);
            Assert.Equal(t.Frozen.HasFlag(FrozenAxes.TurnX) ? 0f : preAng[k].X, ang.X);
            Assert.Equal(t.Frozen.HasFlag(FrozenAxes.TurnY) ? 0f : preAng[k].Y, ang.Y);
            Assert.Equal(t.Frozen.HasFlag(FrozenAxes.TurnZ) ? 0f : preAng[k].Z, ang.Z);
            Assert.True(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, id));
        }

        var expected = new HashSet<uint>();
        foreach (TrackedState t in tracked)
            if (t.Alive && t.Frozen != FrozenAxes.None) expected.Add(t.Id.Value);
        List<uint> list = FrozenList(mass);
        Assert.Equal(expected.Count, list.Count);
        Assert.True(expected.SetEquals(list), $"frozen list disagrees with the live bodies after hold: expected {expected.Count}, list {list.Count}");
    }

    [Fact]
    public void RandomAddRemoveDestroyKeepsFrozenListRightWith500Bodies()
    {
        using var w = new TestWorld();
        var mass = new BodyMass(w.Context);
        IntPtr shape = JoltPhysics.SphereShape_Create(0.5f);
        var tracked = new List<TrackedState>();
        var rng = new Random(20270101);
        try
        {
            for (int i = 0; i < 500; i++)
            {
                BodyId id = CreateRaw(w, shape, new Vector3((i % 50) * 3f, 0f, (i / 50) * 3f));
                tracked.Add(new TrackedState { Id = id, Alive = true, Frozen = FrozenAxes.None });
            }
            for (int step = 0; step < 8000; step++)
            {
                int op = rng.Next(6);
                if (op == 0)
                {
                    BodyId added = CreateRaw(w, shape, new Vector3(rng.Next(-100, 100), rng.Next(-10, 10), rng.Next(-100, 100)));
                    FrozenAxes frozen = rng.Next(2) == 0 ? FrozenAxes.None : RandomFrozen(rng);
                    if (frozen != FrozenAxes.None) mass.SetFrozenAxes(added, frozen);
                    tracked.Add(new TrackedState { Id = added, Alive = true, Frozen = frozen });
                }
                else
                {
                    TrackedState item = tracked[rng.Next(tracked.Count)];
                    if (!item.Alive) continue;
                    if (op <= 2)
                    {
                        FrozenAxes frozen = rng.Next(4) == 0 ? FrozenAxes.None : RandomFrozen(rng);
                        mass.SetFrozenAxes(item.Id, frozen);
                        item.Frozen = frozen;
                    }
                    else if (op <= 4)
                    {
                        mass.SetFrozenAxes(item.Id, FrozenAxes.None);
                        item.Frozen = FrozenAxes.None;
                    }
                    else
                    {
                        DestroyRaw(w, item.Id);
                        item.Alive = false;
                        item.Frozen = FrozenAxes.None;
                    }
                }
                if (step % 500 == 0) CheckAllFrozenStates(w, mass, tracked);
            }
            CheckAllFrozenStates(w, mass, tracked);
        }
        finally
        {
            foreach (TrackedState t in tracked)
                if (t.Alive) DestroyRaw(w, t.Id);
            JoltPhysics.Shape_Release(shape);
        }
    }

    [Fact]
    public void SlotReuseAndStaleEntryDoNotRemoveAnotherFrozenBody()
    {
        using var w = new TestWorld();
        IntPtr shape = JoltPhysics.SphereShape_Create(0.5f);
        BodyId other = default;
        try
        {
            var mass = new BodyMass(w.Context);
            BodyId oldBody = CreateRaw(w, shape, new Vector3(0f, 0f, 0f));
            other = CreateRaw(w, shape, new Vector3(5f, 0f, 0f));
            mass.SetFrozenAxes(oldBody, FrozenAxes.MoveX);
            mass.SetFrozenAxes(other, FrozenAxes.TurnX);
            DestroyRaw(w, oldBody);
            BodyId reused = CreateRaw(w, shape, new Vector3(0f, 0f, 0f));
            Assert.Equal(oldBody.Index, reused.Index);
            Assert.NotEqual(oldBody.Value, reused.Value);

            mass.SetFrozenAxes(reused, FrozenAxes.None);
            mass.SetFrozenAxes(other, FrozenAxes.MoveY);
            mass.HoldFrozenAxes();

            JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, other.Value, new Vec3 { X = 1f, Y = 1f });
            mass.HoldFrozenAxes();
            Vector3 v = VelocityOf(w, other);
            Assert.Equal(1f, v.X, precision: 5);
            Assert.Equal(0f, v.Y, precision: 5);

            List<uint> list = FrozenList(mass);
            Assert.DoesNotContain(oldBody.Value, list);
            Assert.Contains(other.Value, list);
            DestroyRaw(w, reused);
        }
        finally
        {
            if (other.IsValid && JoltPhysics.BodyInterface_IsAdded(w.Context.Bodies, other.Value))
                DestroyRaw(w, other);
            JoltPhysics.Shape_Release(shape);
        }
    }

    [Fact]
    public void FrozenSleepingBodyStaysAsleep()
    {
        using var w = new TestWorld();
        BodyId body = w.Ball(new(1), 0.5f, new Vector3(0f, 5f, 0f));
        var mass = new BodyMass(w.Context);
        mass.SetFrozenAxes(body, FrozenAxes.MoveX | FrozenAxes.TurnX);
        JoltPhysics.BodyInterface_DeactivateBody(w.Context.Bodies, body.Value);
        Assert.False(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, body.Value));

        mass.HoldFrozenAxes();
        Assert.False(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, body.Value));
        w.Step(1);
        mass.HoldFrozenAxes();
        Assert.False(JoltPhysics.BodyInterface_IsActive(w.Context.Bodies, body.Value));
        Assert.Contains(body.Value, FrozenList(mass));

        // Awake again, the body is still listed and held on its frozen component.
        JoltPhysics.BodyInterface_ActivateBody(w.Context.Bodies, body.Value);
        JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, body.Value, new Vec3 { X = 3f, Y = 2f, Z = 1f });
        mass.HoldFrozenAxes();
        Vector3 v = VelocityOf(w, body);
        Assert.Equal(0f, v.X, precision: 4);
        Assert.Equal(2f, v.Y, precision: 4);
    }

    [Fact]
    public void FrozenBodyTakenOutOfTheWorldIsHeldAgainWhenItReturns()
    {
        using var w = new PhysicsWorld(new WorldSettings { WorkerThreads = 0, Gravity = Vector3.Zero });
        BodyDesc desc = BodyDesc.Default;
        desc.Shape = PrimitiveShapes.Box(Vector3.One);
        desc.Kind = BodyKind.Dynamic;
        BodyId body = w.Bodies.Create(desc, IntPtr.Zero, new[] { new ColliderId(1) });
        w.Mass.SetFrozenAxes(body, FrozenAxes.MoveX);
        JoltPhysics.BodyInterface_RemoveBody(w.Context.Bodies, body.Value);
        w.Mass.HoldFrozenAxes();
        JoltPhysics.BodyInterface_AddBody(w.Context.Bodies, body.Value, Activation.Activate);
        w.Mass.SetFrozenAxes(body, FrozenAxes.MoveX);
        JoltPhysics.BodyInterface_SetLinearVelocity(w.Context.Bodies, body.Value, new Vector3(3f, 1f, 0f).ToVec3());
        w.Mass.HoldFrozenAxes();
        Vector3 v = JoltPhysics.BodyInterface_GetLinearVelocity(w.Context.Bodies, body.Value).ToNumerics();
        Assert.Equal(new Vector3(0f, 1f, 0f), v);
    }
}
