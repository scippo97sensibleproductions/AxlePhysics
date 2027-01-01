using System; using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>
/// 32 layers that collide or ignore each other, as in Unity. Jolt sees two object layers per layer (still = 2n, moving = 2n+1),
/// so two still bodies never form a pair. Change it only between steps.
/// </summary>
public sealed class LayerMatrix
{
    public const int LayerCount = 32; internal const int ObjectLayerCount = 66;
    /// <summary>Layer for a body whose colliders have layers of their own: Jolt always makes the pair, and the filter per collider decides.</summary>
    public const int PerCollider = 32;
    readonly IntPtr _pairs; readonly uint[] _masks = new uint[LayerCount];
    internal LayerMatrix(IntPtr pairTable) { _pairs = pairTable; for (int a = 0; a < LayerCount; a++) for (int b = a; b < LayerCount; b++) SetCollides(a, b, true);
        ushort still = ObjectLayer(PerCollider, false), moving = ObjectLayer(PerCollider, true); Set(moving, moving, true);
        for (int a = 0; a < LayerCount; a++) { Set(moving, ObjectLayer(a, true), true); Set(moving, ObjectLayer(a, false), true); Set(still, ObjectLayer(a, true), true); }
        Set(moving, still, true); }
    internal static ushort ObjectLayer(int layer, bool moving) => (ushort)(layer * 2 + (moving ? 1 : 0));
    internal static int LayerOf(ushort objectLayer) => objectLayer >> 1;
    public bool Collides(int a, int b) => (_masks[a] & (1u << b)) != 0;
    public void SetCollides(int a, int b, bool on)
    {
        if (on) { _masks[a] |= 1u << b; _masks[b] |= 1u << a; } else { _masks[a] &= ~(1u << b); _masks[b] &= ~(1u << a); }
        Set(ObjectLayer(a, true), ObjectLayer(b, true), on); Set(ObjectLayer(a, true), ObjectLayer(b, false), on); Set(ObjectLayer(a, false), ObjectLayer(b, true), on);
    }
    void Set(ushort x, ushort y, bool on)
    { if (on) JoltPhysics.ObjectLayerPairFilterTable_EnableCollision(_pairs, x, y); else JoltPhysics.ObjectLayerPairFilterTable_DisableCollision(_pairs, x, y); }
}
