using System;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>One whole-world snapshot (bodies, contacts, constraints) for replay and network prediction. Restoring needs the same set of bodies as at Save; bodies added or removed since will mismatch and Jolt will reject the data.</summary>
public sealed unsafe class WorldSnapshot : IDisposable
{
    readonly WorldContext _context;
    readonly IntPtr _recorder;
    bool _hasData;
    bool _disposed;

    public WorldSnapshot(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _recorder = JoltPhysics.StateRecorderImpl_Create();
        if (_recorder == IntPtr.Zero) throw new InvalidOperationException("Jolt did not create a state recorder.");
    }

    /// <summary>Bytes the held snapshot occupies; zero before any Save or Load.</summary>
    public long Size
    {
        get
        {
            ObjectDisposedException.ThrowIf(_disposed, this);
            return (long)JoltPhysics.StateRecorderImpl_GetDataSize(_recorder);
        }
    }

    public void Save()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        _context.ThrowIfStepping();
        JoltPhysics.StateRecorderImpl_Clear(_recorder);
        JoltPhysics.PhysicsSystem_SaveState(_context.System, _recorder, (uint)StateRecorderState.All);
        _hasData = true;
    }

    /// <summary>False when Jolt rejects the data. Rewinds first, so it can be called repeatedly with the same result.</summary>
    public bool Restore()
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        _context.ThrowIfStepping();
        if (!_hasData) throw new InvalidOperationException("No snapshot has been saved or loaded into this WorldSnapshot.");
        JoltPhysics.StateRecorderImpl_Rewind(_recorder);
        return JoltPhysics.PhysicsSystem_RestoreState(_context.System, _recorder);
    }

    /// <summary>Copies the snapshot bytes for shipping or storing. Returns the byte count written.</summary>
    public int CopyTo(Span<byte> target)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        ulong size = JoltPhysics.StateRecorderImpl_GetDataSize(_recorder);
        if ((ulong)target.Length < size)
            throw new ArgumentException($"Target is {target.Length} bytes; the snapshot needs {size}.", nameof(target));
        if (size == 0) return 0;
        fixed (byte* dst = target)
        {
            ulong copied = JoltPhysics.StateRecorderImpl_CopyData(_recorder, dst, (ulong)target.Length);
            return (int)copied;
        }
    }

    /// <summary>Replaces the held snapshot with bytes from <see cref="CopyTo"/>, ready to Restore.</summary>
    public void Load(ReadOnlySpan<byte> data)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        JoltPhysics.StateRecorderImpl_Clear(_recorder);
        if (!data.IsEmpty)
        {
            fixed (byte* src = data)
                JoltPhysics.StateRecorderImpl_SetData(_recorder, src, (ulong)data.Length);
        }
        _hasData = true;
    }

    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        if (_recorder != IntPtr.Zero) JoltPhysics.StateRecorderImpl_Destroy(_recorder);
    }
}
