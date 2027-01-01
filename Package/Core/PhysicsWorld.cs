using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Owns every part of one world and runs them in a fixed order each step.</summary>
public sealed class PhysicsWorld : IDisposable
{
    readonly WorldContext _context;
    readonly ContactRecorder _recorder;
    readonly ContactTracker _tracker;
    readonly List<ContactRecord> _records = new();
    readonly List<RemovedContact> _removed = new();
    readonly List<ContactChange> _changes = new();
    readonly List<ContactChange> _pendingExits = new();
    BodyId[] _pushIds = Array.Empty<BodyId>();
    Pose[] _pushPoses = Array.Empty<Pose>();
    readonly Func<BodyId, bool> _isAtRest;
    readonly Func<BodyId, bool> _isAwake;
    long _stepCount;
    bool _disposed;
    IContactModifier _modifier;
    IContactEditor _contactEditor;

    public PhysicsWorld(WorldSettings settings = null)
    {
        _context = new WorldContext(settings);
        Colliders = new ColliderTable(); _context.Colliders.Table = Colliders; Colliders.Marks = _context.Colliders.Marks;
        Depenetration = new DepenetrationLimits(_context);
        Bodies = new BodyStore(_context);
        Joints = new JointStore(_context, Bodies);
        Mass = new BodyMass(_context);
        Forces = new ForceAccumulator(_context);
        Ignored = new IgnoredPairs(_context) { Joints = Joints };
        Active = new ActivePoses(_context);
        Interpolation = new PoseInterpolator();
        _recorder = new ContactRecorder(_context) { Modifier = Colliders, Depenetration = Depenetration, PenetrationSlop = _context.PenetrationSlop };
        _isAtRest = IsAtRest;
        _isAwake = Active.IsAwake;
        _tracker = new ContactTracker(_isAtRest, _isAwake);
    }

    public WorldContext Context => _context;
    public ColliderTable Colliders { get; }
    public BodyStore Bodies { get; }
    public JointStore Joints { get; }
    public BodyMass Mass { get; }
    public DepenetrationLimits Depenetration { get; }
    public ForceAccumulator Forces { get; }
    public IgnoredPairs Ignored { get; }
    public ActivePoses Active { get; }
    public PoseInterpolator Interpolation { get; }

    /// <summary>Runs after the surface materials.</summary>
    public IContactModifier Modifier
    {
        get => _modifier;
        set
        {
            _context.ThrowIfStepping();
            if (ReferenceEquals(_modifier, value)) return;
            _modifier = value; Colliders.Next = value;
            _context.Colliders.Marks.AllChanged(); // a Next modifier takes the plain-contact mark away everywhere
        }
    }

    /// <summary>True only while the collider table itself is the recorder's modifier (see <see cref="BodyMarks"/>).</summary>
    internal bool CollidersAreRecorderModifier => ReferenceEquals(_recorder.Modifier, Colliders);

    public IContactEditor ContactEditor
    {
        get => _contactEditor;
        set { _context.ThrowIfStepping(); _contactEditor = value; _recorder.Editor = value; }
    }

    /// <summary>Reports Stay for quiet colliders too (see <see cref="ColliderTable.SetQuiet"/>).</summary>
    public bool ReportQuietContacts
    {
        get => _recorder.KeepQuiet;
        set
        {
            _context.ThrowIfStepping();
            if (_recorder.KeepQuiet == value) return;
            _recorder.KeepQuiet = value;
            _context.Colliders.Marks.AllChanged();
        }
    }

    public Exception TakeEditorError() => _recorder.TakeEditorError();

    public IReadOnlyList<ContactChange> Changes => _changes;
    public long StepCount => _stepCount;

    public ref readonly ContactRecord Record(int recordIndex)
    {
        Span<ContactRecord> span = CollectionsMarshal.AsSpan(_records);
        return ref span[recordIndex];
    }

    public void Step(float seconds)
    {
        _context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(_disposed, this);
        if (seconds <= 0f || float.IsNaN(seconds))
            throw new ArgumentOutOfRangeException(nameof(seconds), seconds, "Step seconds must be positive and not NaN.");

        Forces.Flush();
        Bodies.BeginStep();
        Mass.HoldFrozenAxes();
        if (_contactEditor != null)
        {
            List<uint> modifiableBodies = _context.Colliders.ModifiableBodies;
            for (int i = 0; i < modifiableBodies.Count; i++)
                JoltPhysics.BodyInterface_InvalidateContactCache(_context.HitBodies, modifiableBodies[i]);
        }
        _context.Colliders.Marks.Apply(this);
        _recorder.StepSeconds = seconds;
        _context.Step(seconds);

        _records.Clear();
        _removed.Clear();
        _recorder.Drain(_records, _removed);

        _changes.Clear();
        if (_pendingExits.Count > 0)
        {
            _changes.AddRange(_pendingExits);
            _pendingExits.Clear();
        }
        Active.Read();
        _tracker.Update(_records, _removed, _changes, Active.Bodies, true);
        PushPoses();
        _stepCount++;

        Exception error = _recorder.TakeRecordingError();
        if (error != null)
            throw new InvalidOperationException("Contact recording failed during the step.", error);
    }

    /// <summary>Puts the uniform layer of the body's colliders on the Jolt body, so Jolt itself skips ignored pairs.</summary>
    /// <param name="wakeNeighbours">For a still body whose rules changed: what lies on it may have to fall.</param>
    public void UpdateLayer(BodyId body, bool wakeNeighbours = false)
    {
        _context.ThrowIfStepping();
        int wanted = _context.Colliders.UniformLayer(body);
        if (wanted != LayerMatrix.PerCollider)
        {
            foreach (ColliderId id in _context.Colliders.IdsOf(body))
            {
                // Only an include can allow what the matrix forbids, so only then must Jolt still make the pair.
                if (id.Value != 0 && Ignored.Overrides.Get(id).Include != 0)
                {
                    wanted = LayerMatrix.PerCollider;
                    break;
                }
            }
        }
        if (Bodies.LayerOf(body) != wanted) Bodies.SetLayer(body, wanted);
        if (wakeNeighbours) Bodies.WakeNeighbours(body);
    }

    public void DestroyBody(BodyId body)
    {
        _context.ThrowIfStepping();
        ObjectDisposedException.ThrowIf(_disposed, this);
        Joints.RemoveAll(body);
        _tracker.ForgetBody(body, _pendingExits);
        Interpolation.Untrack(body);
        Forces.Clear(body);
        Depenetration.Forget(body);
        Bodies.Destroy(body);
    }

    public void Dispose()
    {
        if (_disposed) return;
        _context.ThrowIfStepping();
        _disposed = true;
        Joints.Dispose();
        Bodies.Dispose();
        Ignored.Dispose();
        _recorder.Dispose();
        _context.Dispose();
        ShapePairs.ReleaseAll(); // they keep Jolt itself alive; another world that needs them makes new ones
    }

    bool IsAtRest(BodyId body) =>
        JoltPhysics.BodyInterface_IsAdded(_context.HitBodies, body.Value) &&
        !JoltPhysics.BodyInterface_IsActive(_context.HitBodies, body.Value);

    void PushPoses()
    {
        ReadOnlySpan<BodyId> activeIds = Active.Bodies;
        ReadOnlySpan<Pose> activePoses = Active.Poses;
        ReadOnlySpan<BodyId> fell = Active.FellAsleep;
        int activeCount = activeIds.Length;
        int total = activeCount + fell.Length;
        if (total == 0) return;
        EnsurePushCapacity(total);
        int n = 0;
        for (int i = 0; i < activeCount; i++)
        {
            _pushIds[n] = activeIds[i];
            _pushPoses[n] = activePoses[i];
            n++;
        }
        for (int i = 0; i < fell.Length; i++)
        {
            _pushIds[n] = fell[i];
            _pushPoses[n] = Bodies.GetPose(fell[i]);
            n++;
        }
        Interpolation.Push(_pushIds.AsSpan(0, n), _pushPoses.AsSpan(0, n));
    }

    void EnsurePushCapacity(int needed)
    {
        if (_pushIds.Length >= needed && _pushPoses.Length >= needed) return;
        int size = _pushIds.Length == 0 ? 256 : _pushIds.Length;
        while (size < needed) size *= 2;
        Array.Resize(ref _pushIds, size);
        Array.Resize(ref _pushPoses, size);
    }
}
