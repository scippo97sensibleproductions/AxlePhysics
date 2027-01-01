using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>How a CharacterController.Move was stopped, as Unity's CollisionFlags.</summary>
[Flags]
public enum CollisionFlags { None = 0, Sides = 1, Above = 2, Below = 4, CollidedSides = 1, CollidedAbove = 2, CollidedBelow = 4 }

[Flags]
internal enum CharacterSideFlags { None = 0, Sides = 1, Above = 2, Below = 4 }

/// <summary>One unwanted contact of a CharacterController.Move.</summary>
public class ControllerColliderHit
{
    public CharacterController controller { get; internal set; }
    public Collider collider { get; internal set; }
    public Rigidbody rigidbody { get; internal set; }
    public GameObject gameObject { get; internal set; }
    public Transform transform { get; internal set; }
    public Vector3 point { get; internal set; }
    public Vector3 normal { get; internal set; }
    public Vector3 moveDirection { get; internal set; }
    public float moveLength { get; internal set; }
}

/// <summary>Finds OnControllerColliderHit on script types once and calls it without per-message reflection.</summary>
internal static class ControllerHitHandlers
{
    private static readonly ScriptMessage<ControllerColliderHit> HitMessage = new ScriptMessage<ControllerColliderHit>("OnControllerColliderHit");

    public static bool Handles(Type type) => type != null && HitMessage.Handles(type);

    public static bool AnyListener(GameObject go, List<MonoBehaviour> receivers)
    {
        if (go == null) return false;
        receivers.Clear();
        go.GetComponents(receivers);
        for (int i = 0; i < receivers.Count; i++)
        {
            MonoBehaviour script = receivers[i];
            if (script == null) continue;
            if (Handles(script.GetType())) return true;
        }
        receivers.Clear();
        return false;
    }

    public static void Send(GameObject go, ControllerColliderHit hit, List<MonoBehaviour> receivers)
    {
        if (go == null) return;
        receivers.Clear();
        go.GetComponents(receivers);
        for (int i = 0; i < receivers.Count; i++)
        {
            MonoBehaviour script = receivers[i];
            if (script == null) continue;
            if (!HitMessage.Handles(script.GetType())) continue;
            try { HitMessage.Send(script, hit); }
            catch (Exception ex) { Debug.LogException(ex, script); }
        }
        receivers.Clear();
    }
}
