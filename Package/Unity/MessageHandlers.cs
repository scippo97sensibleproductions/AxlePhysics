using System;
using UnityEngine;
namespace AxlePhysics.Unity;

internal enum PhysicsMessage { CollisionEnter, CollisionStay, CollisionExit, TriggerEnter, TriggerStay, TriggerExit }

/// <summary>Finds the physics message methods of script types once and calls them without boxing or allocation.</summary>
internal static class MessageHandlers
{
    private static readonly ScriptMessage<Collision>[] CollisionMessages =
    {
        new ScriptMessage<Collision>("OnCollisionEnter"),
        new ScriptMessage<Collision>("OnCollisionStay"),
        new ScriptMessage<Collision>("OnCollisionExit"),
    };
    private static readonly ScriptMessage<Collider>[] TriggerMessages =
    {
        new ScriptMessage<Collider>("OnTriggerEnter"),
        new ScriptMessage<Collider>("OnTriggerStay"),
        new ScriptMessage<Collider>("OnTriggerExit"),
    };
    private static readonly ScriptMessage<float> JointBreakMessage = new ScriptMessage<float>("OnJointBreak");

    /// <summary>True when the script type declares or inherits a method for the message.</summary>
    public static bool Handles(Type type, PhysicsMessage message)
    {
        if (type == null) return false;
        ScriptMessage<Collision> collision = CollisionFor(message);
        if (collision != null) return collision.Handles(type);
        ScriptMessage<Collider> trigger = TriggerFor(message);
        return trigger != null && trigger.Handles(type);
    }

    public static void Send(MonoBehaviour target, PhysicsMessage message, Collision collision)
    {
        if (target == null) return;
        ScriptMessage<Collision> scriptMessage = CollisionFor(message);
        if (scriptMessage == null) return;
        scriptMessage.Send(target, collision);
    }

    public static void Send(MonoBehaviour target, PhysicsMessage message, Collider other)
    {
        if (target == null) return;
        ScriptMessage<Collider> scriptMessage = TriggerFor(message);
        if (scriptMessage == null) return;
        scriptMessage.Send(target, other);
    }

    /// <summary>Sends OnJointBreak(float) to one script: nothing when its GameObject is inactive, exceptions included.</summary>
    public static void SendJointBreak(MonoBehaviour target, float force)
    {
        if (target == null || target.gameObject == null || !target.gameObject.activeInHierarchy) return;
        if (!JointBreakMessage.Handles(target.GetType())) return;
        try { JointBreakMessage.Send(target, force); }
        catch (Exception ex) { Debug.LogException(ex, target); }
    }

    private static ScriptMessage<Collision> CollisionFor(PhysicsMessage message)
    {
        int i = (int)message;
        return i >= 0 && i < CollisionMessages.Length ? CollisionMessages[i] : null;
    }

    private static ScriptMessage<Collider> TriggerFor(PhysicsMessage message)
    {
        int i = (int)message - (int)PhysicsMessage.TriggerEnter;
        return i >= 0 && i < TriggerMessages.Length ? TriggerMessages[i] : null;
    }
}
