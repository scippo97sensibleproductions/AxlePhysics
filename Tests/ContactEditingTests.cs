using System;
using System.Collections.Generic;
using System.Numerics;
using System.Threading;
using Evergine.Bindings.JoltPhysics;
using Xunit;
namespace AxlePhysics.Tests;

/// <summary>Contact point editing, ignored points, surface velocity and editor errors.</summary>
public sealed class ContactEditingTests
{
    const float Dt = 0.02f;

    static PhysicsWorld World(int workers = 2, bool gravity = true)
        => new(new WorldSettings
        {
            WorkerThreads = workers,
            Gravity = gravity ? new Vector3(0, -9.81f, 0) : Vector3.Zero
        });

    static BodyId Box(PhysicsWorld w, ColliderId collider, Vector3 half, Vector3 at, BodyKind kind = BodyKind.Static,
        bool allowSleep = true, float friction = 0.6f)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = Evergine.Bindings.JoltPhysics.JoltPhysics.BoxShape_Create(half.ToVec3(), 0.02f);
        d.Kind = kind;
        d.Pose = new Pose(at, Quaternion.Identity);
        d.AllowSleep = allowSleep;
        d.Friction = friction;
        return w.Bodies.Create(d, IntPtr.Zero, new[] { collider });
    }

    sealed class CountingEditor : IContactEditor
    {
        public int Calls;
        public void Edit(ref EditableContact contact) => Interlocked.Increment(ref Calls);
    }

    sealed class CaptureEditor : IContactEditor
    {
        public readonly List<float> Separations = new();
        public readonly List<Vector3> Points = new();
        public readonly List<Vector3> Normals = new();
        readonly object _gate = new();
        public void Edit(ref EditableContact contact)
        {
            lock (_gate)
            {
                for (int i = 0; i < contact.PointCount; i++)
                {
                    Separations.Add(contact.GetSeparation(i));
                    Points.Add(contact.GetPoint(i));
                    Normals.Add(contact.Normal);
                }
            }
        }
    }

    sealed class ScaleSeparationEditor : IContactEditor
    {
        readonly float _scale;
        public ScaleSeparationEditor(float scale) => _scale = scale;
        public void Edit(ref EditableContact contact)
        {
            for (int i = 0; i < contact.PointCount; i++)
                contact.SetSeparation(i, contact.GetSeparation(i) * _scale);
        }
    }

    sealed class IgnoreAllEditor : IContactEditor
    {
        public void Edit(ref EditableContact contact)
        {
            for (int i = 0; i < contact.PointCount; i++) contact.Ignore(i);
        }
    }

    sealed class IgnoreLeftEditor : IContactEditor
    {
        public void Edit(ref EditableContact contact)
        {
            for (int i = 0; i < contact.PointCount; i++)
                if (contact.GetPoint(i).X < 0f) contact.Ignore(i);
        }
    }

    sealed class HalveSeparationEditor : IContactEditor
    {
        public readonly List<float> Starts = new();
        public int Calls;
        public void Edit(ref EditableContact contact)
        {
            int call = Interlocked.Increment(ref Calls);
            lock (Starts)
            {
                if (contact.PointCount > 0) Starts.Add(contact.GetSeparation(0));
            }
            for (int i = 0; i < contact.PointCount; i++)
            {
                float separation = contact.GetSeparation(i);
                Vector3 middle = contact.GetPoint(i);
                contact.SetPoint(i, middle - contact.Normal * (separation * 0.25f));
                contact.SetSeparation(i, separation * 0.5f);
            }
            _ = call;
        }
    }

    sealed class TargetVelocityEditor : IContactEditor
    {
        readonly Vector3 _velocity;
        public int Calls;
        public TargetVelocityEditor(Vector3 velocity) => _velocity = velocity;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            contact.TargetVelocity = _velocity;
        }
    }

    sealed class SignedTargetVelocityEditor : IContactEditor
    {
        readonly BodyId _box;
        public int Calls;
        public SignedTargetVelocityEditor(BodyId box) => _box = box;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            // The wanted velocity is A relative to B, and the box should move along +X.
            contact.TargetVelocity = contact.BodyA.Equals(_box) ? Vector3.UnitX : -Vector3.UnitX;
        }
    }

    sealed class RoundTripEditor : IContactEditor
    {
        public int Calls;
        public int Errors;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            try
            {
                Vector3 originalNormal = contact.Normal;
                contact.Normal = new Vector3(2, 0, 0);
                if (Vector3.Distance(contact.Normal, new Vector3(1, 0, 0)) > 1e-4f) Interlocked.Increment(ref Errors);
                contact.Normal = originalNormal;
                if (Vector3.Distance(contact.Normal, originalNormal) > 1e-4f) Interlocked.Increment(ref Errors);
                contact.InverseMassScaleA = 0.25f;
                if (MathF.Abs(contact.InverseMassScaleA - 0.25f) > 1e-6f) Interlocked.Increment(ref Errors);
                contact.InverseMassScaleB = 0.75f;
                if (MathF.Abs(contact.InverseMassScaleB - 0.75f) > 1e-6f) Interlocked.Increment(ref Errors);
                contact.InverseInertiaScaleA = 0.3f;
                if (MathF.Abs(contact.InverseInertiaScaleA - 0.3f) > 1e-6f) Interlocked.Increment(ref Errors);
                contact.InverseInertiaScaleB = 0.7f;
                if (MathF.Abs(contact.InverseInertiaScaleB - 0.7f) > 1e-6f) Interlocked.Increment(ref Errors);
                contact.Friction = 0.123f;
                if (MathF.Abs(contact.Friction - 0.123f) > 1e-6f) Interlocked.Increment(ref Errors);
                contact.Bounce = 0.456f;
                if (MathF.Abs(contact.Bounce - 0.456f) > 1e-6f) Interlocked.Increment(ref Errors);
                bool threw = false;
                try { contact.GetPoint(contact.PointCount); }
                catch (ArgumentOutOfRangeException) { threw = true; }
                if (!threw) Interlocked.Increment(ref Errors);
            }
            catch (ArgumentOutOfRangeException)
            {
                Interlocked.Increment(ref Errors);
            }
        }
    }

    sealed class ThrowingEditor : IContactEditor
    {
        public int Calls;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            throw new InvalidOperationException("editor boom");
        }
    }

    /// <summary>Compares what we read from memory with what Jolt's own functions say.</summary>
    sealed class ManifoldLayoutEditor : IContactEditor
    {
        public int Points;
        public string Difference;
        public void Edit(ref EditableContact contact)
        {
            IntPtr m = contact.ManifoldPointer;
            var view = new ManifoldView(m);
            Same("normal", JoltPhysics.ContactManifold_GetWorldSpaceNormal(m).ToNumerics(), view.JoltNormal);
            Same("depth", JoltPhysics.ContactManifold_GetPenetrationDepth(m), view.PenetrationDepth);
            Same("sub-shape 1", JoltPhysics.ContactManifold_GetSubShapeID1(m), view.SubShapeId1);
            Same("sub-shape 2", JoltPhysics.ContactManifold_GetSubShapeID2(m), view.SubShapeId2);
            Same("count", (uint)JoltPhysics.ContactManifold_GetPointCount(m), view.PointCount);
            for (int i = 0; i < view.PointCount; i++)
            {
                Same("point on 1", JoltPhysics.ContactManifold_GetWorldSpaceContactPointOn1(m, (uint)i).ToNumerics(), view.ReadOn1(i));
                Same("point on 2", JoltPhysics.ContactManifold_GetWorldSpaceContactPointOn2(m, (uint)i).ToNumerics(), view.ReadOn2(i));
                Interlocked.Increment(ref Points);
            }
        }
        void Same<T>(string what, T jolt, T ours) { if (!jolt.Equals(ours)) Difference ??= $"{what}: Jolt says {jolt}, memory says {ours}"; }
    }

    sealed class NonFiniteEditor : IContactEditor
    {
        public int Calls;
        public int Errors;
        public void Edit(ref EditableContact contact)
        {
            Interlocked.Increment(ref Calls);
            try
            {
                if (contact.PointCount <= 0) return;
                Vector3 normal = contact.Normal;
                float separation = contact.GetSeparation(0);
                float friction = contact.Friction;
                contact.Normal = new Vector3(float.PositiveInfinity, 0f, 0f);
                contact.SetSeparation(0, float.PositiveInfinity);
                contact.Friction = float.NaN;
                if (Vector3.Distance(contact.Normal, normal) > 1e-4f) Interlocked.Increment(ref Errors);
                if (MathF.Abs(contact.GetSeparation(0) - separation) > 1e-4f) Interlocked.Increment(ref Errors);
                if (MathF.Abs(contact.Friction - friction) > 1e-6f) Interlocked.Increment(ref Errors);
            }
            catch (Exception)
            {
                Interlocked.Increment(ref Errors);
            }
        }
    }

    static BodyId NewCollider(PhysicsWorld w, out ColliderId id, bool modifiable = false, bool trigger = false)
    {
        id = w.Colliders.Allocate(in SurfaceMaterial.Default, 0, trigger);
        if (modifiable) w.Colliders.SetModifiable(id, true);
        return default;
    }

    static (PhysicsWorld World, BodyId Floor, BodyId Box) RestingBox(bool modifiable, bool gravity = true, bool allowSleep = true)
    {
        var w = World(gravity: gravity);
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        if (modifiable)
        {
            w.Colliders.SetModifiable(floorCollider, true);
            w.Colliders.SetModifiable(boxCollider, true);
        }
        BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.4f, 0), BodyKind.Dynamic, allowSleep);
        w.Context.Colliders.Refresh(floor);
        w.Context.Colliders.Refresh(box);
        return (w, floor, box);
    }

    [Fact]
    public void LayoutMatchesRecordOfIdenticalRun()
    {
        var capture = new CaptureEditor();
        ContactRecord baselineRecord = default;
        Vector3 baselineStart = default;
        float baselineY;
        using (var w = World(gravity: false))
        {
            ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
            BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.4f, 0), BodyKind.Dynamic, false);
            baselineStart = w.Bodies.GetPose(box).Position;
            for (int i = 0; i < 5; i++) w.Step(Dt);
            for (int i = 0; i < w.Changes.Count; i++)
            {
                int index = w.Changes[i].RecordIndex;
                if (index >= 0) { baselineRecord = w.Record(index); break; }
            }
            baselineY = w.Bodies.GetPose(box).Position.Y;
        }
        Assert.True(baselineRecord.PointCount > 0);
        float baselineSeparation = baselineRecord.P0.Separation;
        Vector3 baselinePoint = baselineRecord.P0.Point;
        Vector3 baselineNormal = baselineRecord.P0.Normal;

        float editedY;
        using (var w = World(gravity: false))
        {
            ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            w.Colliders.SetModifiable(floorCollider, true);
            Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
            BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.4f, 0), BodyKind.Dynamic, false);
            w.Context.Colliders.Refresh(w.Bodies.Count > 0 ? default : default);
            w.ContactEditor = capture;
            for (int i = 0; i < 5; i++) w.Step(Dt);
            editedY = w.Bodies.GetPose(box).Position.Y;
        }
        Assert.True(MathF.Abs(editedY - baselineY) < 1e-4f, $"y {editedY} vs {baselineY}");
        Assert.True(capture.Separations.Count > 0);
        float minDiff = float.PositiveInfinity;
        for (int i = 0; i < capture.Separations.Count; i++)
            minDiff = MathF.Min(minDiff, MathF.Abs(capture.Separations[i] - baselineSeparation));
        Assert.True(minDiff < 1e-4f, $"separation diff {minDiff}");
        bool foundPoint = false;
        bool foundNormal = false;
        for (int i = 0; i < capture.Points.Count; i++)
        {
            if (Vector3.Distance(capture.Points[i], baselinePoint) < 1e-4f) foundPoint = true;
            if (Vector3.Distance(capture.Normals[i], baselineNormal) < 1e-4f) foundNormal = true;
        }
        Assert.True(foundPoint, "edited point not found in baseline record");
        Assert.True(foundNormal, "edited normal not found in baseline record");
        _ = baselineStart;
    }

    [Fact]
    public void EditorOnlyCalledForModifiableNonTrigger()
    {
        var editor = new CountingEditor();
        using (var w = World())
        {
            ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
            BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, false);
            w.ContactEditor = editor;
            for (int i = 0; i < 10; i++) w.Step(Dt);
            Assert.Equal(0, editor.Calls);
        }

        var editor2 = new CountingEditor();
        using (var w = World())
        {
            ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default, 0, true);
            ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            w.Colliders.SetModifiable(floorCollider, true);
            w.Colliders.SetModifiable(boxCollider, true);
            BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
            BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.55f, 0), BodyKind.Dynamic, false);
            w.Context.Colliders.Refresh(floor);
            w.Context.Colliders.Refresh(box);
            w.ContactEditor = editor2;
            for (int i = 0; i < 10; i++) w.Step(Dt);
            Assert.Equal(0, editor2.Calls);
        }
    }

    [Fact]
    public void ScaledSeparationHoldsOverlappingBox()
    {
        float startY;
        float editedY;
        var scene0 = RestingBox(false, gravity: false, allowSleep: false); using (scene0.World) { var w = scene0.World; var box = scene0.Box;
            startY = w.Bodies.GetPose(box).Position.Y;
            for (int i = 0; i < 8; i++) w.Step(Dt);
            float pushedY = w.Bodies.GetPose(box).Position.Y;
            Assert.True(pushedY - startY > 0.05f, $"without editor moved {pushedY - startY}");
        }
        var scene2 = RestingBox(true, gravity: false, allowSleep: false); using (scene2.World) { var w = scene2.World; var floor = scene2.Floor; var box = scene2.Box;
            w.Bodies.SetPose(box, new Pose(new Vector3(0, 0.4f, 0), Quaternion.Identity), false);
            w.ContactEditor = new ScaleSeparationEditor(0.1f);
            startY = w.Bodies.GetPose(box).Position.Y;
            for (int i = 0; i < 8; i++) w.Step(Dt);
            editedY = w.Bodies.GetPose(box).Position.Y;
            _ = floor;
            Assert.True(MathF.Abs(editedY - startY) < 0.001f, $"moved {editedY - startY}");
        }
    }

    [Fact]
    public void HalvedSeparationDoesNotStack()
    {
        var editor = new HalveSeparationEditor();
        var scene = RestingBox(true, allowSleep: false);
        BodyId box = scene.Box;
        using var w = scene.World;
        w.ContactEditor = editor;
        for (int i = 0; i < 80; i++) w.Step(Dt);
        // Let it settle at rest under the halving editor.
        for (int i = 0; i < 20 && w.Bodies.IsAwake(box); i++) w.Step(Dt);
        editor.Starts.Clear();
        editor.Calls = 0;
        for (int i = 0; i < 60; i++) w.Step(Dt);
        Assert.True(editor.Starts.Count >= 40, $"starts {editor.Starts.Count}");
        int start = Math.Max(0, editor.Starts.Count - 20);
        float first = editor.Starts[start];
        float last = editor.Starts[editor.Starts.Count - 1];
        float min = float.PositiveInfinity;
        float max = float.NegativeInfinity;
        for (int i = start; i < editor.Starts.Count; i++)
        {
            min = MathF.Min(min, editor.Starts[i]);
            max = MathF.Max(max, editor.Starts[i]);
        }
        float variation = max - min;
        float scale = MathF.Max(MathF.Abs(first), 1e-6f);
        Assert.True(variation / scale < 0.1f || MathF.Abs(last) > MathF.Abs(first) * 0.5f,
            $"first {first} last {last} min {min} max {max}");
        Assert.True(MathF.Abs(last) > 1e-5f, $"separation collapsed to {last}");
    }

    [Fact]
    public void IgnoringAllPointsFallsThroughAndIgnoringLeftTips()
    {
        var scene3 = RestingBox(true); using (scene3.World) { var w = scene3.World; var box = scene3.Box;
            w.ContactEditor = new IgnoreAllEditor();
            for (int i = 0; i < 60; i++) w.Step(Dt);
            Assert.True(w.Bodies.GetPose(box).Position.Y < -0.5f, $"y {w.Bodies.GetPose(box).Position.Y}");
        }

        var scene4 = RestingBox(true, allowSleep: false); using (scene4.World) { var w = scene4.World; var box = scene4.Box;
            w.ContactEditor = new IgnoreLeftEditor();
            bool sawFewer = false;
            float lowestUp = 1f, leanX = 0f;
            for (int i = 0; i < 120; i++)
            {
                w.Step(Dt);
                // It slides right as it tips and lies flat again once its left corners pass x = 0, so the peak counts.
                Vector3 up = Vector3.Transform(Vector3.UnitY, w.Bodies.GetPose(box).Rotation);
                if (up.Y < lowestUp) { lowestUp = up.Y; leanX = up.X; }
                for (int j = 0; j < w.Changes.Count; j++)
                {
                    int index = w.Changes[j].RecordIndex;
                    if (index >= 0 && w.Record(index).PointCount < 4) sawFewer = true;
                }
            }
            Assert.True(sawFewer, "no record with fewer points");
            Assert.True(leanX < -0.15f, $"box did not tip to the left, lean {leanX}");
        }
    }

    [Fact]
    public void TargetVelocityMovesBox()
    {
        float velocity = TargetVelocityRun(boxFirst: false);
        Assert.True(MathF.Abs(velocity - 1f) < 0.1f, $"velocity {velocity}");
        float velocityOther = TargetVelocityRun(boxFirst: true);
        Assert.True(MathF.Abs(velocityOther - 1f) < 0.1f, $"velocity other {velocityOther}");
    }

    static float TargetVelocityRun(bool boxFirst)
    {
        using var w = World();
        var material = new SurfaceMaterial(1f, 1f, 0f, CombineMode.Average, CombineMode.Average);
        ColliderId floorCollider = w.Colliders.Allocate(in material);
        ColliderId boxCollider = w.Colliders.Allocate(in material);
        w.Colliders.SetModifiable(floorCollider, true);
        w.Colliders.SetModifiable(boxCollider, true);
        BodyId box;
        BodyId floor;
        if (!boxFirst)
        {
            floor = Box(w, floorCollider, new Vector3(20, 0.5f, 20), new Vector3(0, -0.5f, 0));
            box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.4f, 0), BodyKind.Dynamic, false, 1f);
        }
        else
        {
            box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.4f, 0), BodyKind.Dynamic, false, 1f);
            floor = Box(w, floorCollider, new Vector3(20, 0.5f, 20), new Vector3(0, -0.5f, 0));
        }
        w.Context.Colliders.Refresh(floor);
        w.Context.Colliders.Refresh(box);
        var editor = new SignedTargetVelocityEditor(box);
        w.ContactEditor = editor;
        for (int i = 0; i < 50; i++) w.Step(Dt);
        Assert.True(editor.Calls > 0);
        return w.Bodies.GetVelocity(box).X;
    }

    [Fact]
    public void NormalAndMassScalesRoundTripAndExceptionDoesNotStopStep()
    {
        var editor = new RoundTripEditor();
        var scene5 = RestingBox(true, allowSleep: false); using (scene5.World) { var w = scene5.World;
            w.ContactEditor = editor;
            for (int i = 0; i < 10; i++) w.Step(Dt);
            Assert.True(editor.Calls > 0);
            Assert.Equal(0, editor.Errors);
        }

        var throwing = new ThrowingEditor();
        var scene6 = RestingBox(true, allowSleep: false); using (scene6.World) { var w = scene6.World; var box = scene6.Box;
            w.ContactEditor = throwing;
            for (int i = 0; i < 5; i++) w.Step(Dt);
            Assert.True(throwing.Calls > 0);
            Assert.True(w.Bodies.GetPose(box).Position.Y > 0f);
            Exception error = w.TakeEditorError();
            Assert.NotNull(error);
            Assert.IsType<InvalidOperationException>(error);
            Assert.Null(w.TakeEditorError());
        }
    }

    [Fact]
    public void ManifoldLayoutMatchesNativeCalls()
    {
        var probe = new ManifoldLayoutEditor();
        using var w = World(workers: 1, gravity: false);
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        ColliderId boxCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        w.Colliders.SetModifiable(floorCollider, true);
        w.Colliders.SetModifiable(boxCollider, true);
        BodyId floor = Box(w, floorCollider, new Vector3(10, 0.5f, 10), new Vector3(0, -0.5f, 0));
        BodyId box = Box(w, boxCollider, new Vector3(0.5f, 0.5f, 0.5f), new Vector3(0, 0.4f, 0), BodyKind.Dynamic, false);
        w.Context.Colliders.Refresh(floor);
        w.Context.Colliders.Refresh(box);
        w.ContactEditor = probe;
        for (int i = 0; i < 3; i++) w.Step(Dt);
        Assert.Null(probe.Difference);
        Assert.True(probe.Points >= 4, $"only {probe.Points} points compared");
    }

    [Fact]
    public void NonFiniteAssignmentsChangeNothing()
    {
        var editor = new NonFiniteEditor();
        var scene = RestingBox(true, gravity: false, allowSleep: false);
        using var w = scene.World;
        w.ContactEditor = editor;
        for (int i = 0; i < 5; i++) w.Step(Dt);
        Assert.True(editor.Calls > 0);
        Assert.Equal(0, editor.Errors);
    }

    [Fact]
    public void ManyBoxesWithEditorAllocateNothing()
    {
        using var w = World(workers: 4);
        ColliderId floorCollider = w.Colliders.Allocate(in SurfaceMaterial.Default);
        w.Colliders.SetModifiable(floorCollider, true);
        BodyId floor = Box(w, floorCollider, new Vector3(30, 0.5f, 30), new Vector3(0, -0.5f, 0));
        var editor = new CountingEditor();
        var bodies = new BodyId[200];
        for (int i = 0; i < 200; i++)
        {
            ColliderId collider = w.Colliders.Allocate(in SurfaceMaterial.Default);
            w.Colliders.SetModifiable(collider, true);
            float x = -7f + (i % 20) * 0.75f;
            float z = -4f + (i / 20) * 0.9f;
            bodies[i] = Box(w, collider, new Vector3(0.4f, 0.4f, 0.4f), new Vector3(x, 0.55f, z), BodyKind.Dynamic, false);
            w.Context.Colliders.Refresh(bodies[i]);
        }
        w.Context.Colliders.Refresh(floor);
        w.ContactEditor = editor;
        for (int i = 0; i < 30; i++) w.Step(Dt);
        Assert.True(editor.Calls > 0);
        w.Step(Dt);
        w.Step(Dt);
        _ = w.Bodies.GetPose(bodies[0]);
        long allocated = Allocations.Steady(() =>
        {
            for (int i = 0; i < 30; i++)
            {
                w.Step(Dt);
                _ = w.Bodies.GetPose(bodies[0]);
            }
        });
        Assert.True(allocated == 0, $"allocated {allocated}");
    }
}
