using System;
using System.Collections.Generic;
using UnityEngine;
using Xunit;

public class FakeObjectsTests : IDisposable
{
    static readonly List<string> Log = new();

    public FakeObjectsTests() { FakeEngine.Reset(); Log.Clear(); }
    public void Dispose() => GameObject.DestroyAll();

    sealed class Recorder : MonoBehaviour
    {
        internal string Tag = "";
        void Awake() => Log.Add(Tag + ".Awake");
        void OnEnable() => Log.Add(Tag + ".OnEnable");
        void OnDisable() => Log.Add(Tag + ".OnDisable");
        void OnDestroy() => Log.Add(Tag + ".OnDestroy");
        void OnTransformParentChanged() => Log.Add(Tag + ".ParentChanged");
        public void Update() => Log.Add(Tag + ".Update");
        public void FixedUpdate() => Log.Add(Tag + ".FixedUpdate");
    }

    sealed class PrivateRecorder : MonoBehaviour
    {
        internal static readonly List<string> Events = new();
        void Awake() => Events.Add("Awake");
        void OnEnable() => Events.Add("OnEnable");
    }

    [Fact]
    public void AddOnActiveObject_AwakeThenOnEnable()
    {
        var go = new GameObject("root");
        Recorder r = go.AddComponent<Recorder>();
        r.Tag = "r";
        Assert.Equal(new[] { ".Awake", ".OnEnable" }, Log);
    }

    [Fact]
    public void AddOnInactiveObject_NothingUntilActive()
    {
        var go = new GameObject("root");
        go.SetActive(false);
        Recorder r = go.AddComponent<Recorder>();
        r.Tag = "r";
        Assert.Empty(Log);
        go.SetActive(true);
        Assert.Equal(new[] { "r.Awake", "r.OnEnable" }, Log);
    }

    [Fact]
    public void DisableAndReenable_RoutesEnabledFlag()
    {
        var go = new GameObject("root");
        Recorder r = go.AddComponent<Recorder>();
        r.Tag = "r";
        Log.Clear();
        r.enabled = false;
        Assert.Equal(new[] { "r.OnDisable" }, Log);
        Assert.False(r.isActiveAndEnabled);
        Log.Clear();
        r.enabled = true;
        Assert.Equal(new[] { "r.OnEnable" }, Log);
        Assert.True(r.isActiveAndEnabled);
    }

    [Fact]
    public void DeactivatedParent_DisablesChildrenAndReenableReenables()
    {
        var parent = new GameObject("parent");
        Recorder p = parent.AddComponent<Recorder>(); p.Tag = "p";
        var child = new GameObject("child");
        child.transform.SetParent(parent.transform, worldPositionStays: false);
        Recorder c = child.AddComponent<Recorder>(); c.Tag = "c";
        Log.Clear();
        parent.SetActive(false);
        Assert.Equal(new[] { "p.OnDisable", "c.OnDisable" }, Log);
        Assert.False(child.activeInHierarchy);
        Log.Clear();
        parent.SetActive(true);
        Assert.Equal(new[] { "p.OnEnable", "c.OnEnable" }, Log);
        Assert.True(child.activeInHierarchy);
    }

    [Fact]
    public void Destroy_ActiveEnabledChildComponents_BecomeNull()
    {
        var parent = new GameObject("parent");
        Recorder p = parent.AddComponent<Recorder>(); p.Tag = "p";
        var child = new GameObject("child");
        child.transform.SetParent(parent.transform, worldPositionStays: false);
        Recorder c = child.AddComponent<Recorder>(); c.Tag = "c";
        Log.Clear();
        Object.Destroy(child.gameObject);
        Assert.False(child.gameObject == null); // deferred until end of frame
        Object.FlushDestroyed();
        Assert.Equal(new[] { "c.OnDisable", "c.OnDestroy" }, Log);
        Assert.True(child.gameObject == null);
        Assert.True(c == null);
        Assert.True(child.transform == null);
        Assert.False(parent.gameObject == null);
    }

    [Fact]
    public void DestroyImmediate_ComponentTakesEffectNow()
    {
        var go = new GameObject("root");
        Recorder r = go.AddComponent<Recorder>(); r.Tag = "r";
        Log.Clear();
        Object.DestroyImmediate(r);
        Assert.Equal(new[] { "r.OnDisable", "r.OnDestroy" }, Log);
        Assert.True(r == null);
        Assert.Null(go.GetComponent<Recorder>());
    }

    [Fact]
    public void Broadcast_CallsOnlyActiveEnabled()
    {
        var go = new GameObject("a");
        Recorder r = go.AddComponent<Recorder>(); r.Tag = "r";
        var off = new GameObject("b");
        Recorder o = off.AddComponent<Recorder>(); o.Tag = "o";
        o.enabled = false;
        Log.Clear();
        GameObject.Broadcast("Update");
        Assert.Equal(new[] { "r.Update" }, Log);
        Log.Clear();
        GameObject.Broadcast("FixedUpdate");
        Assert.Equal(new[] { "r.FixedUpdate" }, Log);
    }

    [Fact]
    public void PrivateNestedComponentViaConstructor_AwakeRuns()
    {
        var go = new GameObject("root", typeof(PrivateRecorder));
        Assert.Equal(new[] { "Awake", "OnEnable" }, PrivateRecorder.Events);
        Assert.NotNull(go.GetComponent<PrivateRecorder>());
    }

    [Fact]
    public void SetParent_SendsOnTransformParentChangedWhenActive()
    {
        var a = new GameObject("a");
        Recorder ra = a.AddComponent<Recorder>(); ra.Tag = "a";
        var b = new GameObject("b");
        Recorder rb = b.AddComponent<Recorder>(); rb.Tag = "b";
        var child = new GameObject("child");
        child.transform.SetParent(a.transform, worldPositionStays: false);
        Recorder rc = child.AddComponent<Recorder>(); rc.Tag = "c";
        Log.Clear();
        child.transform.SetParent(b.transform, worldPositionStays: false);
        Assert.Equal(new[] { "c.ParentChanged" }, Log);
    }

    [Fact]
    public void WorldPose_GrandchildUnderRotatedScaledParents()
    {
        // Half-angle: 90 degrees about Y is sin(45°)=0.7071068, cos(45°)=0.7071068.
        float s = 0.7071068f, c = 0.7071068f;
        var root = new GameObject("root");
        root.transform.localPosition = new Vector3(10f, 0f, 0f);
        root.transform.localRotation = new Quaternion(0f, s, 0f, c);
        root.transform.localScale = new Vector3(2f, 1f, 1f);

        var mid = new GameObject("mid");
        mid.transform.SetParent(root.transform, worldPositionStays: false);
        mid.transform.localPosition = new Vector3(1f, 0f, 0f);
        mid.transform.localRotation = Quaternion.identity;
        mid.transform.localScale = new Vector3(3f, 1f, 1f);

        var leaf = new GameObject("leaf");
        leaf.transform.SetParent(mid.transform, worldPositionStays: false);
        leaf.transform.localPosition = new Vector3(0f, 0f, 2f);
        leaf.transform.localRotation = Quaternion.identity;

        // Rotating +90° about Y maps +X to -Z and +Z to +X (right-hand rule).
        // Root scale (2,1,1) on mid offset (1,0,0) -> (2,0,0) then rotated -> (0,0,-2), plus root pos (10,0,0).
        // Leaf offset (0,0,2): mid scale (3,1,1) leaves (0,0,2); root scale leaves (0,0,2); rotated -> (2,0,0).
        // World leaf = (12, 0, -2).
        AssertVec(new Vector3(12f, 0f, -2f), leaf.transform.position, 1e-4f);
        AssertVec(new Vector3(0f, 0f, -1f), leaf.transform.rotation * Vector3.right, 1e-4f);
        AssertVec(new Vector3(6f, 1f, 1f), leaf.transform.lossyScale, 1e-4f);
        AssertVec(new Vector3(10f, 0f, -2f), mid.transform.position, 1e-4f);
    }

    [Fact]
    public void SettingPosition_UnderRotatedParent_ReadsBack()
    {
        float s = 0.7071068f, c = 0.7071068f;
        var root = new GameObject("root");
        root.transform.localPosition = Vector3.zero;
        root.transform.localRotation = new Quaternion(0f, s, 0f, c); // +90° about Y
        var child = new GameObject("child");
        child.transform.SetParent(root.transform, worldPositionStays: false);
        child.transform.position = new Vector3(0f, 0f, 5f);
        AssertVec(new Vector3(0f, 0f, 5f), child.transform.position, 1e-4f);
        // Inverse rotation of the parent maps world (0,0,5) to local (-5,0,0).
        AssertVec(new Vector3(-5f, 0f, 0f), child.transform.localPosition, 1e-4f);
    }

    [Fact]
    public void Reparent_WorldPositionStays_KeepsWorldPose()
    {
        float s = 0.7071068f, c = 0.7071068f;
        var a = new GameObject("a");
        a.transform.localPosition = new Vector3(1f, 2f, 3f);
        a.transform.localRotation = new Quaternion(0f, s, 0f, c);
        var b = new GameObject("b");
        b.transform.localPosition = new Vector3(-4f, 0f, 2f);
        b.transform.localRotation = new Quaternion(s, 0f, 0f, c); // +90° about X
        b.transform.localScale = new Vector3(2f, 2f, 2f);

        var child = new GameObject("child");
        child.transform.SetParent(a.transform, worldPositionStays: false);
        child.transform.localPosition = new Vector3(1f, 0f, 1f);
        child.transform.localRotation = Quaternion.identity;
        Vector3 beforePos = child.transform.position;
        Quaternion beforeRot = child.transform.rotation;

        child.transform.SetParent(b.transform, worldPositionStays: true);
        AssertVec(beforePos, child.transform.position, 1e-4f);
        AssertQuat(beforeRot, child.transform.rotation, 1e-4f);

        child.transform.SetParent(null, worldPositionStays: true);
        AssertVec(beforePos, child.transform.position, 1e-4f);
        AssertQuat(beforeRot, child.transform.rotation, 1e-4f);
    }

    [Fact]
    public void CreateInstance_CallsOnEnableAndInstantiateClones()
    {
        PhysicsMaterialCheck m = ScriptableObject.CreateInstance<PhysicsMaterialCheck>();
        Assert.Equal(1, m.EnableCount);
        m.Value = 42;
        var clone = Object.Instantiate(m);
        Assert.Equal(42, clone.Value);
        Assert.Equal(2, clone.EnableCount); // the copied 1, plus its own OnEnable
        Assert.NotSame(m, clone);
        Assert.NotEqual(m.GetEntityId(), clone.GetEntityId());
    }

    sealed class PhysicsMaterialCheck : ScriptableObject
    {
        internal int Value;
        internal int EnableCount;
        internal event Action Changed;
        internal void Raise() => Changed?.Invoke();
        void OnEnable() { EnableCount++; Raise(); }
    }

    [Fact]
    public void TransformPointAndInverse_RoundTrip()
    {
        float s = 0.7071068f, c = 0.7071068f;
        var root = new GameObject("root");
        root.transform.localPosition = new Vector3(3f, 1f, -2f);
        root.transform.localRotation = new Quaternion(0f, s, 0f, c);
        root.transform.localScale = new Vector3(2f, 1f, 3f);
        Vector3 local = new Vector3(1f, 2f, 3f);
        Vector3 world = root.transform.TransformPoint(local);
        AssertVec(local, root.transform.InverseTransformPoint(world), 1e-3f);
        AssertVec(world, root.transform.localToWorldMatrix.MultiplyPoint(local), 1e-4f);
    }

    static void AssertVec(Vector3 expected, Vector3 actual, float tol)
    {
        Assert.True(MathF.Abs(expected.x - actual.x) <= tol, $"x: expected {expected.x}, got {actual.x}");
        Assert.True(MathF.Abs(expected.y - actual.y) <= tol, $"y: expected {expected.y}, got {actual.y}");
        Assert.True(MathF.Abs(expected.z - actual.z) <= tol, $"z: expected {expected.z}, got {actual.z}");
    }

    static void AssertQuat(Quaternion expected, Quaternion actual, float tol)
    {
        float d1 = MathF.Abs(expected.x - actual.x) + MathF.Abs(expected.y - actual.y) + MathF.Abs(expected.z - actual.z) + MathF.Abs(expected.w - actual.w);
        float d2 = MathF.Abs(-expected.x - actual.x) + MathF.Abs(-expected.y - actual.y) + MathF.Abs(-expected.z - actual.z) + MathF.Abs(-expected.w - actual.w);
        Assert.True(Math.Min(d1, d2) <= tol, $"quat: expected {expected}, got {actual}");
    }
}
