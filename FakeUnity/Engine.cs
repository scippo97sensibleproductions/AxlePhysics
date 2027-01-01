using System;
using System.Collections;
using System.Collections.Generic;
using System.Threading;
using Unity.Collections;
using UnityEngine.Rendering;


namespace UnityEngine
{

/// <summary>Records log calls instead of printing them; nothing is thrown.</summary>
public static class Debug
{
    internal static readonly List<(string Kind, string Text)> Entries = new();

    public static void Log(object message) => Add("Log", message?.ToString() ?? "null", null);
    public static void Log(object message, object context) => Add("Log", message?.ToString() ?? "null", context);
    public static void LogWarning(object message) => Add("Warning", message?.ToString() ?? "null", null);
    public static void LogWarning(object message, object context) => Add("Warning", message?.ToString() ?? "null", context);
    public static void LogError(object message) => Add("Error", message?.ToString() ?? "null", null);
    public static void LogError(object message, object context) => Add("Error", message?.ToString() ?? "null", context);
    public static void LogException(Exception exception) => Add("Exception", exception?.ToString() ?? "null", null);
    public static void LogException(Exception exception, object context) => Add("Exception", exception?.ToString() ?? "null", context);

    static void Add(string kind, string text, object context)
    {
        if (context != null) text += $" (context: {ContextName(context)})";
        Entries.Add((kind, text));
    }

    static string ContextName(object context) =>
        context is Object unityObject ? unityObject.name : context.ToString();
}

/// <summary>Frame clock; kept as doubles internally so stepping stays exact.</summary>
public static class Time
{ public static float realtimeSinceStartup { get; set; }
    internal static double TimeDouble;
    internal static double FixedTimeDouble;
    internal static double DeltaTimeDouble;
    internal static double FixedDeltaTimeDouble = 0.02;

    public static float time => (float)TimeDouble;
    public static double timeAsDouble => TimeDouble;
    public static float fixedTime => (float)FixedTimeDouble;
    public static double fixedTimeAsDouble => FixedTimeDouble;
    public static float deltaTime => (float)DeltaTimeDouble;
    public static float fixedDeltaTime { get => (float)FixedDeltaTimeDouble; set => FixedDeltaTimeDouble = value; }
    public static float unscaledTime => time;
    public static double unscaledTimeAsDouble => TimeDouble;
    public static float unscaledDeltaTime => deltaTime;
    public static float fixedUnscaledTime => fixedTime;
    public static double fixedUnscaledTimeAsDouble => FixedTimeDouble;
    public static float fixedUnscaledDeltaTime => fixedDeltaTime;
    public static float maximumDeltaTime { get; internal set; } = 0.33333334f;
    public static float timeScale { get; internal set; } = 1f;
    public static int frameCount { get; internal set; }
    internal static void Reset() { TimeDouble = 0; FixedTimeDouble = 0; DeltaTimeDouble = 0; FixedDeltaTimeDouble = 0.02; frameCount = 0; }
}

/// <summary>Whether we run as if in play mode; quit is raised by hand in tests.</summary>
public static class Application
{
    public static bool isPlaying { get; internal set; } = true;
    public static event Action quitting;

    internal static void RaiseQuitting() => quitting?.Invoke();
    internal static void Reset() { isPlaying = true; quitting = null; }
}

namespace LowLevel
{

/// <summary>The player loop under test: a copy out, the stored loop in.</summary>
public static class PlayerLoop
{
    static PlayerLoopSystem s_current = DefaultLoop();

    public static PlayerLoopSystem GetCurrentPlayerLoop() => Clone(s_current);
    public static PlayerLoopSystem GetDefaultPlayerLoop() => Clone(DefaultLoop());
    public static void SetPlayerLoop(PlayerLoopSystem loop) => s_current = loop;

    internal static void Reset() => s_current = DefaultLoop();

    static PlayerLoopSystem Clone(PlayerLoopSystem loop)
    {
        var copy = loop;
        if (loop.subSystemList != null)
        {
            copy.subSystemList = new PlayerLoopSystem[loop.subSystemList.Length];
            for (int i = 0; i < loop.subSystemList.Length; i++) copy.subSystemList[i] = Clone(loop.subSystemList[i]);
        }
        return copy;
    }

    static PlayerLoopSystem SystemFor(Type type, PlayerLoopSystem.UpdateFunction fn = null) =>
        new() { type = type, updateDelegate = fn };

    static PlayerLoopSystem Phase(Type type, params PlayerLoopSystem[] subs) =>
        new() { type = type, subSystemList = subs };

    static PlayerLoopSystem DefaultLoop() => new()
    {
        subSystemList = new[]
        {
            Phase(typeof(UnityEngine.PlayerLoop.EarlyUpdate),
                SystemFor(typeof(UnityEngine.PlayerLoop.EarlyUpdate.PhysicsResetInterpolatedTransformPosition))),
            Phase(typeof(UnityEngine.PlayerLoop.FixedUpdate),
                SystemFor(typeof(UnityEngine.PlayerLoop.FixedUpdate.ScriptRunBehaviourFixedUpdate), () => GameObject.Broadcast("FixedUpdate")),
                SystemFor(typeof(UnityEngine.PlayerLoop.FixedUpdate.PhysicsFixedUpdate)),
                SystemFor(typeof(UnityEngine.PlayerLoop.FixedUpdate.ScriptRunDelayedFixedFrameRate))),
            Phase(typeof(UnityEngine.PlayerLoop.PreUpdate),
                SystemFor(typeof(UnityEngine.PlayerLoop.PreUpdate.PhysicsUpdate))),
            Phase(typeof(UnityEngine.PlayerLoop.Update),
                SystemFor(typeof(UnityEngine.PlayerLoop.Update.ScriptRunBehaviourUpdate), () => GameObject.Broadcast("Update"))),
        },
    };
}
} // namespace UnityEngine.LowLevel

/// <summary>A mesh held in memory: vertices plus triangle submeshes.</summary>
public sealed partial class Mesh : Object
{
    readonly List<SubMesh> _subMeshes = new();
    Vector3[] _vertices = Array.Empty<Vector3>();

    public bool isReadable { get; internal set; } = true;
    public Vector3[] vertices
    {
        get => _vertices;
        set => _vertices = value ?? Array.Empty<Vector3>();
    }
    public int[] triangles
    {
        get => _subMeshes.Count > 0 ? _subMeshes[0].Indices : Array.Empty<int>();
        set
        {
            _subMeshes.Clear();
            if (value != null && value.Length > 0)
                _subMeshes.Add(new SubMesh { Indices = value, Topology = MeshTopology.Triangles });
        }
    }
    public int vertexCount => _vertices.Length;
    public int subMeshCount => _subMeshes.Count;

    /// <summary>Adds one submesh for tests; pass the topology it should report.</summary>
    internal void AddSubMesh(int[] indices, MeshTopology topology = MeshTopology.Triangles) =>
        _subMeshes.Add(new SubMesh { Indices = indices ?? Array.Empty<int>(), Topology = topology });

    // Unity names this SetSubmesh; spelling it with a lowercase m kept the call sites here simple.
    internal void SetSubmesh(int index, int[] indices, MeshTopology topology = MeshTopology.Triangles)
    {
        while (_subMeshes.Count <= index) _subMeshes.Add(new SubMesh());
        _subMeshes[index] = new SubMesh { Indices = indices ?? Array.Empty<int>(), Topology = topology };
    }

    struct SubMesh
    {
        public int[] Indices;
        public MeshTopology Topology;
    }

    /// <summary>Snapshot of one mesh's data; Length is 1, or 0 for a null mesh.</summary>
    public struct MeshDataArray : IDisposable
    {
        readonly MeshData[] _data;
        readonly bool _disposed;

        internal MeshDataArray(MeshData[] data) => _data = data;

        public int Length => _data?.Length ?? 0;
        public MeshData this[int index] => _data[index];
        public void Dispose() { }
    }

    /// <summary>One mesh's vertices and submesh index lists.</summary>
    public struct MeshData
    {
        readonly Vector3[] _vertices;
        readonly SubMesh[] _subMeshes;

        internal MeshData(Mesh mesh)
        {
            _vertices = mesh._vertices;
            _subMeshes = mesh._subMeshes.ToArray();
        }

        public int vertexCount => _vertices?.Length ?? 0;
        public int subMeshCount => _subMeshes?.Length ?? 0;

        public SubMeshDescriptor GetSubMesh(int index)
        {
            var sub = _subMeshes[index];
            return new SubMeshDescriptor(0, sub.Indices.Length, sub.Topology) { baseVertex = 0 };
        }

        public void GetVertices(NativeArray<Vector3> vertices)
        {
            if (vertices.Length < vertexCount)
                throw new ArgumentException($"Destination array has {vertices.Length} elements; {vertexCount} are needed.", nameof(vertices));
            for (int i = 0; i < vertexCount; i++) vertices[i] = _vertices[i];
        }

        public void GetIndices(NativeArray<int> indices, int submesh, bool applyBaseVertex = true)
        {
            var list = _subMeshes[submesh].Indices;
            if (indices.Length < list.Length)
                throw new ArgumentException($"Destination array has {indices.Length} elements; {list.Length} are needed.", nameof(indices));
            for (int i = 0; i < list.Length; i++) indices[i] = list[i];
        }
    }

    /// <summary>How many times mesh data was acquired; tests check the main-thread copy ran once.</summary>
    internal static int AcquireCount { get; private set; }

    /// <summary>Main-thread only: fails off the thread that called FakeEngine.Reset, and for unreadable meshes.</summary>
    public static MeshDataArray AcquireReadOnlyMeshData(Mesh mesh)
    {
        if (Thread.CurrentThread != FakeEngine.MainThread)
            throw new InvalidOperationException("AcquireReadOnlyMeshData must be called on the main thread.");
        if (mesh != null && !mesh.isReadable)
            throw new InvalidOperationException("Mesh is not readable.");
        AcquireCount++;
        return mesh == null
            ? new MeshDataArray(Array.Empty<MeshData>())
            : new MeshDataArray(new[] { new MeshData(mesh) });
    }

    internal static void ResetCount() => AcquireCount = 0;
}

/// <summary>The fake engine's clock and player loop, stepped by hand in tests.</summary>
internal static class FakeEngine
{
    internal static Thread MainThread { get; private set; }

    public static void Reset()
    {
        MainThread = Thread.CurrentThread;
        GameObject.DestroyAll();
        Debug.Entries.Clear();
        Time.Reset();
        Application.Reset();
        UnityEngine.LowLevel.PlayerLoop.Reset();
        Mesh.ResetCount();
    }

    public static void Frame(float seconds)
    {
        Time.TimeDouble += seconds;
        Time.DeltaTimeDouble = seconds;
        Time.frameCount++;
        RunPhase(typeof(UnityEngine.PlayerLoop.EarlyUpdate));
        while (Time.TimeDouble - Time.FixedTimeDouble >= Time.FixedDeltaTimeDouble - 1e-6)
        {
            Time.FixedTimeDouble += Time.FixedDeltaTimeDouble;
            RunPhase(typeof(UnityEngine.PlayerLoop.FixedUpdate));
        }
        RunPhase(typeof(UnityEngine.PlayerLoop.PreUpdate));
        RunPhase(typeof(UnityEngine.PlayerLoop.Update));
        MonoBehaviour.StepCoroutines();
        Object.FlushDestroyed();
    }

    static void RunPhase(Type phaseType)
    {
        var loop = UnityEngine.LowLevel.PlayerLoop.GetCurrentPlayerLoop();
        if (loop.subSystemList == null) return;
        for (int i = 0; i < loop.subSystemList.Length; i++)
        {
            var phase = loop.subSystemList[i];
            if (phase.type != phaseType || phase.subSystemList == null) continue;
            for (int j = 0; j < phase.subSystemList.Length; j++)
                phase.subSystemList[j].updateDelegate?.Invoke();
        }
    }
}
} // namespace UnityEngine

namespace UnityEngine.Jobs
{

/// <summary>One Transform's world pose for a job; invalid once destroyed.</summary>
public struct TransformAccess
{
    readonly Transform _transform;

    internal TransformAccess(Transform transform) => _transform = transform;

    public bool isValid => _transform != null && !Object.IsDestroyed(_transform);
    public Vector3 position => _transform.position;
    public Quaternion rotation => _transform.rotation;
    public Vector3 localPosition => _transform.localPosition;
    public Matrix4x4 localToWorldMatrix => _transform.localToWorldMatrix;

    public void SetPositionAndRotation(Vector3 position, Quaternion rotation) => _transform.SetPositionAndRotation(position, rotation);

    public void GetPositionAndRotation(out Vector3 position, out Quaternion rotation)
    {
        position = _transform.position;
        rotation = _transform.rotation;
    }
}

/// <summary>A fixed-capacity list of Transforms handed to transform jobs.</summary>
public struct TransformAccessArray : IDisposable
{
    sealed class Shared
    {
        public readonly List<Transform> Items = new();
        public int Capacity;
        public bool Disposed;
    }

    readonly Shared _shared;

    public TransformAccessArray(int capacity, int desiredJobCount = -1)
    {
        _shared = new Shared { Capacity = capacity };
        Unity.Collections.NativeMemory.LiveCountUp();
    }

    public bool isCreated => _shared != null && !_shared.Disposed;
    public int length => _shared.Items.Count;
    public int capacity => _shared.Capacity;

    public Transform this[int index]
    {
        get => _shared.Items[index];
        set => _shared.Items[index] = value;
    }

    public void Add(Transform transform)
    {
        ThrowIfDisposed();
        if (_shared.Items.Count >= _shared.Capacity)
            throw new InvalidOperationException("TransformAccessArray is at capacity.");
        _shared.Items.Add(transform);
    }

    public void RemoveAtSwapBack(int index)
    {
        ThrowIfDisposed();
        int last = _shared.Items.Count - 1;
        _shared.Items[index] = _shared.Items[last];
        _shared.Items.RemoveAt(last);
    }

    internal TransformAccess AccessAt(int index) => new(_shared.Items[index]);

    public void Dispose()
    {
        if (_shared == null || _shared.Disposed) return;
        _shared.Disposed = true;
        Unity.Collections.NativeMemory.LiveCountDown();
    }

    void ThrowIfDisposed()
    {
        if (_shared == null || _shared.Disposed) throw new ObjectDisposedException(nameof(TransformAccessArray));
    }
}

/// <summary>Returned by a scheduled job; jobs here already ran, so Complete is a no-op.</summary>
public interface IJobParallelForTransform
{
    void Execute(int index, TransformAccess transform);
}

/// <summary>Runs a transform job at once, on the calling thread.</summary>
public static class IJobParallelForTransformExtensions
{
    public static Unity.Jobs.JobHandle ScheduleByRef<T>(this ref T job, TransformAccessArray transforms, Unity.Jobs.JobHandle dependsOn = default)
        where T : struct, IJobParallelForTransform => ScheduleReadOnlyByRef(ref job, transforms, 1, dependsOn);

    public static Unity.Jobs.JobHandle ScheduleReadOnlyByRef<T>(this ref T job, TransformAccessArray transforms, int batchSize, Unity.Jobs.JobHandle dependsOn = default)
        where T : struct, IJobParallelForTransform
    {
        for (int i = 0; i < transforms.length; i++)
            job.Execute(i, transforms.AccessAt(i));
        return default;
    }
}
} // namespace UnityEngine.Jobs

namespace Unity.Collections
{

/// <summary>Counts live native arrays so leak tests can check nothing is left.</summary>
public static class NativeMemory
{
    static int s_live;
    public static int Live => s_live;
    internal static void LiveCountUp() => Interlocked.Increment(ref s_live);
    internal static void LiveCountDown() => Interlocked.Decrement(ref s_live);
    internal static void Reset() => s_live = 0;
}

/// <summary>A managed array behind Unity's NativeArray shape; struct copies share it.</summary>
public struct NativeArray<T> : IDisposable, IEnumerable<T> where T : struct
{
    internal sealed class Shared
    {
        public T[] Data;
        public bool Disposed;
    }

    // Native memory does not move, and code keeps pointers into it between calls.
    static T[] Pinned(int length) => System.Runtime.CompilerServices.RuntimeHelpers.IsReferenceOrContainsReferences<T>() ? new T[length] : GC.AllocateArray<T>(length, pinned: true);
    static T[] Pinned(T[] source)
    {
        T[] data = Pinned(source.Length);
        Array.Copy(source, data, source.Length);
        return data;
    }

    readonly Shared _shared;
    readonly int _start;
    readonly int _length;
    readonly bool _owns;

    public NativeArray(int length, Allocator allocator, NativeArrayOptions options = NativeArrayOptions.ClearMemory)
    {
        _shared = new Shared { Data = Pinned(length) };
        _start = 0; _length = length; _owns = true;
        NativeMemory.LiveCountUp();
    }

    public NativeArray(T[] array, Allocator allocator)
    {
        _shared = new Shared { Data = Pinned(array) };
        _start = 0; _length = array.Length; _owns = true;
        NativeMemory.LiveCountUp();
    }

    public NativeArray(NativeArray<T> array, Allocator allocator)
    {
        array.ThrowIfDisposed();
        _shared = new Shared { Data = Pinned(array.ToArray()) };
        _start = 0; _length = array._length; _owns = true;
        NativeMemory.LiveCountUp();
    }

    NativeArray(Shared shared, int start, int length)
    {
        _shared = shared; _start = start; _length = length; _owns = false;
    }

    public int Length => _shared is null ? 0 : _length;
    public bool IsCreated => _shared != null && !_shared.Disposed;

    public T this[int index]
    {
        get { ThrowIfDisposed(); if ((uint)index >= (uint)_length) throw new IndexOutOfRangeException(); return _shared.Data[_start + index]; }
        set { ThrowIfDisposed(); if ((uint)index >= (uint)_length) throw new IndexOutOfRangeException(); _shared.Data[_start + index] = value; }
    }

    public void Dispose()
    {
        if (_shared == null || _shared.Disposed || !_owns) return;
        _shared.Disposed = true;
        NativeMemory.LiveCountDown();
    }

    void ThrowIfDisposed()
    {
        if (_shared == null || _shared.Disposed) throw new ObjectDisposedException(nameof(NativeArray<T>));
    }

    public void CopyFrom(T[] array)
    {
        ThrowIfDisposed();
        if (array.Length != Length) throw new ArgumentException("Source and destination lengths differ.", nameof(array));
        Array.Copy(array, 0, _shared.Data, _start, _length);
    }

    public void CopyFrom(NativeArray<T> array)
    {
        ThrowIfDisposed();
        array.ThrowIfDisposed();
        if (array.Length != Length) throw new ArgumentException("Source and destination lengths differ.", nameof(array));
        Array.Copy(array._shared.Data, array._start, _shared.Data, _start, _length);
    }

    public void CopyTo(T[] array)
    {
        ThrowIfDisposed();
        if (array.Length != Length) throw new ArgumentException("Source and destination lengths differ.", nameof(array));
        Array.Copy(_shared.Data, _start, array, 0, _length);
    }

    public Span<T> AsSpan()
    {
        ThrowIfDisposed();
        return _shared.Data.AsSpan(_start, _length);
    }

    public ReadOnlySpan<T> AsReadOnlySpan()
    {
        ThrowIfDisposed();
        return _shared.Data.AsSpan(_start, _length);
    }

    public T[] ToArray()
    {
        ThrowIfDisposed();
        return _shared.Data.AsSpan(_start, _length).ToArray();
    }

    public NativeArray<T> GetSubArray(int start, int length)
    {
        ThrowIfDisposed();
        if (start < 0 || length < 0 || start > _length - length)
            throw new ArgumentOutOfRangeException(nameof(start), "Sub-array is outside the array.");
        return new NativeArray<T>(_shared, _start + start, length);
    }

    public ReadOnly AsReadOnly()
    {
        ThrowIfDisposed();
        return new ReadOnly(_shared, _start, _length);
    }

    public Enumerator GetEnumerator() => new(this);
    IEnumerator<T> IEnumerable<T>.GetEnumerator() => GetEnumerator();
    IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();

    public struct Enumerator : IEnumerator<T>
    {
        readonly NativeArray<T> _array;
        int _index;
        internal Enumerator(NativeArray<T> array) { _array = array; _index = -1; }
        public T Current => _array[_index];
        object IEnumerator.Current => Current;
        public bool MoveNext() => ++_index < _array.Length;
        public void Reset() => _index = -1;
        public void Dispose() { }
    }

    /// <summary>Read-only view of a NativeArray, as Unity.Collections' NativeArray&lt;T&gt;.ReadOnly.</summary>
    public readonly struct ReadOnly
    {
        readonly Shared _shared;
        readonly int _start;
        readonly int _length;
        internal ReadOnly(Shared shared, int start, int length) { _shared = shared; _start = start; _length = length; }

        public int Length => _shared is null ? 0 : _length;
        public bool IsCreated => _shared != null && !_shared.Disposed;
        public T this[int index]
        {
            get { ThrowIfDisposed(); if ((uint)index >= (uint)_length) throw new IndexOutOfRangeException(); return _shared.Data[_start + index]; }
        }
        public ReadOnlySpan<T> AsReadOnlySpan()
        {
            ThrowIfDisposed();
            return _shared.Data.AsSpan(_start, _length);
        }
        void ThrowIfDisposed()
        {
            if (_shared == null || _shared.Disposed) throw new ObjectDisposedException(nameof(ReadOnly));
        }
    }
}
} // namespace Unity.Collections

namespace Unity.Jobs
{

/// <summary>An already-finished job.</summary>
public struct JobHandle
{
    public bool IsCompleted => true;
    public void Complete() { }
    public static void CompleteAll(params JobHandle[] jobs) { }
    public static JobHandle CombineDependencies(JobHandle job0, JobHandle job1) => default;
}
} // namespace Unity.Jobs
