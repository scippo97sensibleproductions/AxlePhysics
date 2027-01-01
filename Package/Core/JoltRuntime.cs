using System; using System.Runtime.InteropServices; using System.Runtime.Intrinsics.X86; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Counts users of Jolt's process-wide state: set up for the first one, torn down after the last.</summary>
public static unsafe class JoltRuntime
{
    static readonly object Gate = new(); static int _users;
    /// <summary>Whether this processor has the instructions JoltC.dll is built for. Ask it at startup to show players your own message.</summary>
    public static bool ProcessorSupported => Avx2.IsSupported && Fma.IsSupported && Bmi1.IsSupported && Lzcnt.IsSupported;
    public static void Acquire()
    {
        // Before any native call: on an older processor the library would end the whole program without a message.
        if (!ProcessorSupported) throw new PlatformNotSupportedException("AxlePhysics needs a processor with AVX2, FMA, BMI1 and LZCNT (Intel since 2013, AMD since 2015).");
        lock (Gate) { if (_users++ > 0) return;
            JoltPhysics.RegisterDefaultAllocator(); JoltPhysics.Init(); JoltPhysics.CreateFactory(); JoltPhysics.RegisterTypes(); }
    }
    public static void Release()
    {
        lock (Gate) { if (--_users > 0) return;
            ThreadShapes.ReleaseAll(); JoltPhysics.UnregisterTypes(); JoltPhysics.DestroyFactory(); JoltPhysics.Shutdown(); }
    }
    public static string LastError() { byte* e = JoltPhysics.GetLastError(); return e == null ? "" : Marshal.PtrToStringUTF8((IntPtr)e) ?? ""; }
}
