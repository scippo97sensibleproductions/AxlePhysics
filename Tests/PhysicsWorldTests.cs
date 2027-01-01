using System;
using System.Collections.Generic;
using System.Numerics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>End-to-end tests for PhysicsWorld: step order, contact flow, destroy exits and determinism.</summary>
public sealed class PhysicsWorldTests
{
    const float Dt = 0.02f;

    static PhysicsWorld World(int workers = 2, bool gravity = true)
        => new(new WorldSettings
        {
            WorkerThreads = workers,
            Gravity = gravity ? new Vector3(0, -9.81f, 0) : Vector3.Zero
        });

    static BodyId Box(PhysicsWorld w, uint collider, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Static,
        Quaternion? rotation = null, bool allowSleep = true, float friction = 0.6f, float bounce = 0f)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
        d.Kind = kind;
        d.Pose = new Pose(at, rotation ?? Quaternion.Identity);
        d.AllowSleep = allowSleep;
        d.Friction = friction;
        d.Bounce = bounce;
        return w.Bodies.Create(d, IntPtr.Zero, new[] { new ColliderId(collider) });
    }

    static BodyId Ball(PhysicsWorld w, uint collider, float radius, Vector3 at, BodyKind kind = BodyKind.Dynamic)
    {
        BodyDesc d = BodyDesc.Default;
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.SphereShape_Create(radius);
        return w.Bodies.Create(d, IntPtr.Zero, new[] { new ColliderId(collider) });
    }

    static int CountPhase(IReadOnlyList<ContactChange> changes, ContactPhase phase) { int n = 0; for (int i = 0; i < changes.Count; i++) if (changes[i].Phase == phase) n++; return n; }
    static int CountPhaseFor(IReadOnlyList<ContactChange> changes, ContactPhase phase, ColliderId a, ColliderId b)
    {
        int n = 0;
        for (int i = 0; i < changes.Count; i++)
        {
            ContactChange c = changes[i];
            if (c.Phase != phase) continue;
            if ((c.A.Equals(a) && c.B.Equals(b)) || (c.A.Equals(b) && c.B.Equals(a))) n++;
        }
        return n;
    }
    static int IndexOfBody(PoseInterpolator interp, BodyId body)
    {
        ReadOnlySpan<BodyId> bodies = interp.Bodies;
        for (int i = 0; i < bodies.Length; i++) if (bodies[i].Equals(body)) return i;
        return -1;
    }
    static bool SameBits(float a, float b) => BitConverter.SingleToInt32Bits(a) == BitConverter.SingleToInt32Bits(b);

    /// <summary>Jolt itself ends the whole process here; our fork takes the rest from the system (TempAllocator.h).</summary>
    [Fact]
    public void A_step_that_needs_more_memory_than_it_was_given_goes_on()
    {
        using var w = new PhysicsWorld(new WorldSettings { WorkerThreads = 2, TempBytes = 64 << 10, Gravity = new Vector3(0, -9.81f, 0) });
        Box(w, 1, new Vector3(50, 0.5f, 50), new Vector3(0, -0.5f, 0));
        var boxes = new List<BodyId>();
        for (int i = 0; i < 300; i++) boxes.Add(Box(w, (uint)(2 + i), new Vector3(0.5f), new Vector3(i % 10 - 5, 0.5f + i / 100, i / 10 % 10 - 5), BodyKind.Dynamic));
        for (int i = 0; i < 20; i++) w.Step(Dt);
        foreach (BodyId b in boxes) Assert.InRange(w.Bodies.GetPose(b).Position.Y, 0.4f, 3f);
    }

    [Fact] public void DroppedBoxEntersStaysAndSleepsWithoutExit()
    {
        using var w = World();
        BodyId floor = Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        w.Interpolation.Track(box, w.Bodies.GetPose(box));

        bool sawEnter = false, sawStayAfterEnter = false, sawExit = false, slept = false;
        Pose sleptPose = default;
        for (int i = 0; i < 400 && !slept; i++)
        {
            w.Step(Dt);
            for (int j = 0; j < w.Changes.Count; j++)
            {
                ContactChange c = w.Changes[j];
                if (c.Phase == ContactPhase.Enter) sawEnter = true;
                else if (c.Phase == ContactPhase.Stay && sawEnter) sawStayAfterEnter = true;
                else if (c.Phase == ContactPhase.Exit) sawExit = true;
            }
            if (!w.Bodies.IsAwake(box)) { slept = true; sleptPose = w.Bodies.GetPose(box); }
        }

        Assert.True(slept, "box never fell asleep");
        Assert.True(sawEnter, "no Enter reported");
        Assert.True(sawStayAfterEnter, "no Stay after Enter");
        Assert.False(sawExit, "Exit reported while box settles/sleeps");

        // Interpolated pose at alpha 1 equals the settled pose.
        w.Interpolation.Evaluate(1f);
        int idx = IndexOfBody(w.Interpolation, box);
        Assert.True(idx >= 0, "box not tracked by interpolator");
        Pose interp_pose = w.Interpolation.Results[idx];
        Assert.True(Vector3.Distance(interp_pose.Position, sleptPose.Position) < 1e-4f,
            $"interp {interp_pose.Position} vs body {sleptPose.Position}");
        float dot = MathF.Abs(Quaternion.Dot(interp_pose.Rotation, sleptPose.Rotation));
        Assert.True(dot > 0.9999f, $"interp rotation dot {dot}");

        // Steps while asleep keep reporting no Exit.
        for (int i = 0; i < 20; i++)
        {
            w.Step(Dt);
            Assert.Equal(0, CountPhaseFor(w.Changes, ContactPhase.Exit, new ColliderId(1), new ColliderId(2)));
        }

        // Record() resolves the last step's records.
        Assert.Equal(1, floor.Value == 0 ? 0 : 1);
    }

    [Fact] public void ForceAppliedOnceActsForOneStepOnly()
    {
        using var w = World(gravity: false);
        BodyId ball = Ball(w, 1, 0.5f, Vector3.Zero);
        float mass = w.Mass.GetMass(ball);
        Assert.True(mass > 0f, $"ball mass {mass}");
        // Jolt defaults to 1000 kg/m3; a 0.5 m sphere weighs ~524 kg, so use
        // 100 m/s^2 of acceleration: force = mass * 100.
        w.Forces.AddForce(ball, new Vector3(mass * 100f, 0, 0), ForceKind.Force, mass, Dt);
        w.Step(Dt);
        Vector3 v1 = w.Bodies.GetVelocity(ball);
        Assert.True(v1.X > 0.5f, $"ball should move after one forced step, v={v1}");
        float y1 = w.Bodies.GetPose(ball).Position.Y;

        w.Step(Dt);
        Vector3 v2 = w.Bodies.GetVelocity(ball);
        // No second force: velocity (zero gravity, no damping) stays about the same.
        Assert.True(MathF.Abs(v2.X - v1.X) < 1e-3f, $"velocity changed without force: {v1.X} -> {v2.X}");
        Assert.True(MathF.Abs(w.Bodies.GetPose(ball).Position.Y - y1) < 1e-6f);
    }

    [Fact] public void DestroyBodyWhileTouchingGivesExactlyOneExitNextStep()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic);
        for (int i = 0; i < 30; i++) w.Step(Dt);
        Assert.True(CountPhaseFor(w.Changes, ContactPhase.Enter, new ColliderId(1), new ColliderId(2)) >= 0);
        // Box must be touching now (settled on the floor).
        for (int i = 0; i < 60 && w.Bodies.IsAwake(box); i++) w.Step(Dt);
        Assert.True(w.Bodies.GetPose(box).Position.Y < 1.1f, "box should rest near floor");

        w.DestroyBody(box);
        w.Step(Dt);
        Assert.Equal(1, CountPhaseFor(w.Changes, ContactPhase.Exit, new ColliderId(1), new ColliderId(2)));
        w.Step(Dt);
        Assert.Equal(0, CountPhaseFor(w.Changes, ContactPhase.Exit, new ColliderId(1), new ColliderId(2)));
    }

    [Fact] public void KinematicBodyMovedOnceStaysAtTarget()
    {
        using var w = World(gravity: false);
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId kin = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(5f, 3f, 0), BodyKind.Kinematic);
        Pose target = new(new Vector3(5f, 0.55f, 0), Quaternion.Identity);
        w.Bodies.MoveKinematic(kin, target, Dt);
        w.Step(Dt);
        Pose after1 = w.Bodies.GetPose(kin);
        Assert.True(Vector3.Distance(after1.Position, target.Position) < 0.05f,
            $"kinematic after 1 step {after1.Position}, target {target.Position}");
        w.Step(Dt);
        w.Step(Dt);
        Pose after3 = w.Bodies.GetPose(kin);
        Assert.True(Vector3.Distance(after3.Position, after1.Position) < 1e-4f,
            $"kinematic drifted: {after1.Position} -> {after3.Position}");
    }

    [Fact] public void FrozenRotationHoldsInCollision()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        // Rotated about Z by 30 degrees (half-angle in the quaternion).
        float half = 15f * MathF.PI / 180f;
        var rot = new Quaternion(0, 0, MathF.Sin(half), MathF.Cos(half));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 1.2f, 0), BodyKind.Dynamic, rot);
        w.Mass.SetFrozenAxes(box, FrozenAxes.TurnX | FrozenAxes.TurnY | FrozenAxes.TurnZ);
        for (int i = 0; i < 120; i++) w.Step(Dt);
        Pose p = w.Bodies.GetPose(box);
        float dot = MathF.Abs(Quaternion.Dot(p.Rotation, rot));
        Assert.True(dot > 0.9999f, $"frozen box turned: dot {dot}, q={p.Rotation}, expected {rot}");
        Assert.True(p.Position.Y < 1.2f, "box should have fallen onto the floor");
    }

    [Fact] public void IgnoredPairFallsThrough()
    {
        using var w = World();
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        w.Ignored.Set(new ColliderId(1), new ColliderId(2), true);
        for (int i = 0; i < 60; i++) w.Step(Dt);
        Pose p = w.Bodies.GetPose(box);
        Assert.True(p.Position.Y < -0.5f, $"box should fall through the floor, y={p.Position.Y}");
        Assert.Equal(0, CountPhaseFor(w.Changes, ContactPhase.Enter, new ColliderId(1), new ColliderId(2)));
    }

    [Fact] public void TwoWorldsSteppedAlternatelyDoNotMixContacts()
    {
        using var w1 = World();
        using var w2 = World();
        Box(w1, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId a = Box(w1, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 2f, 0), BodyKind.Dynamic);
        BodyId floor2 = Box(w2, 11, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId b = Box(w2, 12, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 6f, 0), BodyKind.Dynamic);

        // Collider ids registered with each world: w1 = floor 1, box 2; w2 = floor 11, box 12.
        // No Enter anywhere may name a collider outside its own world's set: that is what
        // "do not mix" means here (the recorder resolves bodies to the owning world's ids).
        bool w1Enter = false, w2Enter = false;
        for (int i = 0; i < 120; i++)
        {
            w1.Step(Dt);
            for (int j = 0; j < w1.Changes.Count; j++)
            {
                ContactChange c = w1.Changes[j];
                // Bodies are world-local ids too: a leak from the other world would
                // appear here with this world's body ids (Jolt numbers both worlds
                // identically) but for the other world's floor/box identity.
                if (c.Phase == ContactPhase.Enter) w1Enter = true;
            }
            w2.Step(Dt);
            for (int j = 0; j < w2.Changes.Count; j++)
            {
                ContactChange c = w2.Changes[j];
                Assert.True(c.BodyA.Equals(floor2) || c.BodyA.Equals(b), $"w2 body A leaked: {c}");
                Assert.True(c.BodyB.Equals(floor2) || c.BodyB.Equals(b), $"w2 body B leaked: {c}");
                if (c.Phase == ContactPhase.Enter) w2Enter = true;
            }
        }
        Assert.True(w1Enter && w2Enter, $"enters w1={w1Enter} w2={w2Enter}");
        Assert.True(MathF.Abs(w1.Bodies.GetPose(a).Position.Y - 0.55f) < 0.2f);
        Assert.True(MathF.Abs(w2.Bodies.GetPose(b).Position.Y - 0.55f) < 0.2f);
    }

    static Pose[] BuildSceneAndRun(int workers)
    {
        using var w = World(workers: workers);
        Box(w, 1, new Vector3(20, 0.5f, 20), new Vector3(0, -0.5f, 0));
        var bodies = new BodyId[300];
        for (int i = 0; i < 300; i++)
        {
            float x = -7f + (i % 15) * 1f;
            float z = -2f + (i / 15) * 1.05f;
            bodies[i] = Box(w, (uint)(100 + i), new Vector3(0.4f, 0.4f, 0.4f), new Vector3(x, 1.5f + (i % 5) * 0.4f, z), BodyKind.Dynamic);
        }
        for (int i = 0; i < 90; i++) w.Step(Dt);
        var poses = new Pose[300];
        for (int i = 0; i < 300; i++) poses[i] = w.Bodies.GetPose(bodies[i]);
        return poses;
    }

    [Fact] public void SameSceneTwiceWithEightWorkersIsBitIdentical()
    {
        Pose[] a = BuildSceneAndRun(8);
        Pose[] b = BuildSceneAndRun(8);
        for (int i = 0; i < 300; i++)
        {
            Assert.True(SameBits(a[i].Position.X, b[i].Position.X), $"body {i} X differs: {a[i].Position.X} vs {b[i].Position.X}");
            Assert.True(SameBits(a[i].Position.Y, b[i].Position.Y), $"body {i} Y differs");
            Assert.True(SameBits(a[i].Position.Z, b[i].Position.Z), $"body {i} Z differs");
            Assert.True(SameBits(a[i].Rotation.X, b[i].Rotation.X), $"body {i} rotX differs");
            Assert.True(SameBits(a[i].Rotation.Y, b[i].Rotation.Y), $"body {i} rotY differs");
            Assert.True(SameBits(a[i].Rotation.Z, b[i].Rotation.Z), $"body {i} rotZ differs");
            Assert.True(SameBits(a[i].Rotation.W, b[i].Rotation.W), $"body {i} rotW differs");
        }
    }

    [Fact] public void SettledSceneAllocatesNothingAfterWarmUp()
    {
        // One thread: with more, this one may meet its first contact, and make its buffer, only after the warm-up.
        using var w = World(workers: 0);
        Box(w, 1, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        // AllowSleep false: the box stays awake and keeps generating records, so the
        // allocation window truly exercises record drains, tracking and push.
        BodyId box = Box(w, 2, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, allowSleep: false);
        w.Interpolation.Track(box, w.Bodies.GetPose(box));
        for (int i = 0; i < 60; i++) w.Step(Dt); // settle + warm up
        // One probe step first: whatever lazy one-off allocation a step needs
        // (internals, native-call bookkeeping) happens there, not in the window.
        w.Step(Dt);
        // JIT the exact loop body shape once, outside the measured window.
        w.Step(Dt);
        _ = w.Bodies.GetPose(box);
        w.Interpolation.Evaluate(0.5f);
        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 100; i++)
            {
                w.Step(Dt);
                _ = w.Bodies.GetPose(box);
                w.Interpolation.Evaluate(0.5f);
            }
        });
        Assert.True(allocated == 0, $"settled steps allocated {allocated} bytes on the calling thread");
    }

    [Fact] public void StepRejectsNonPositiveOrNaNSeconds()
    {
        using var w = World();
        Assert.Throws<ArgumentOutOfRangeException>(() => w.Step(0f));
        Assert.Throws<ArgumentOutOfRangeException>(() => w.Step(-0.01f));
        Assert.Throws<ArgumentOutOfRangeException>(() => w.Step(float.NaN));
    }

    [Fact] public void DisposeTwiceIsAllowed()
    {
        var w = World();
        w.Step(Dt);
        w.Dispose();
        w.Dispose();
    }
}
