using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>
/// Knows which colliders have a script that listens for physics messages, so that a contact nobody hears about costs next to nothing.
/// Adding a script raises no event, so colliders are asked again: on every contact that starts or ends, and in turns while contacts last.
/// </summary>
internal static class ContactListeners
{
    /// <summary>Steps until every collider was asked again.</summary>
    const int Round = 50;

    static readonly List<MonoBehaviour> s_scripts = new();
    static int s_moment = 1;
    static int s_next;

    /// <summary>After this, colliders are asked again: a step began, or a script ran and may have added others.</summary>
    public static void Renew() => s_moment++;

    /// <summary>Whether a script on the collider's GameObject or its Rigidbody's listens for the message.</summary>
    public static bool Hears(PhysicsWorld world, Collider collider, PhysicsMessage message)
    {
        bool lasting = message is PhysicsMessage.CollisionStay or PhysicsMessage.TriggerStay;
        if (collider.HeardAt == 0 || (!lasting && collider.HeardAt != s_moment)) Ask(world, collider);
        return (collider.Hears & (1 << (int)message)) != 0;
    }

    /// <summary>Asks the next few colliders, so a script added during a contact is found within a second.</summary>
    public static void AskSome(PhysicsWorld world, List<Collider> colliders)
    {
        for (int left = Math.Min(colliders.Count, Math.Max(32, colliders.Count / Round)); left > 0; left--)
        {
            if (s_next >= colliders.Count) s_next = 0;
            Collider collider = colliders[s_next++];
            // Never in a contact yet: the first contact asks.
            if (collider != null && collider.HeardAt != 0) Ask(world, collider);
        }
    }

    static void Ask(PhysicsWorld world, Collider collider)
    {
        int hears = ScriptsOn(collider.gameObject);
        Rigidbody body = collider.Host?.Rigidbody;
        if (body != null && !ReferenceEquals(body.gameObject, collider.gameObject)) hears |= ScriptsOn(body.gameObject);
        collider.Hears = (byte)hears;
        collider.HeardAt = s_moment;
        const int stays = 1 << (int)PhysicsMessage.CollisionStay | 1 << (int)PhysicsMessage.TriggerStay;
        world.Colliders.SetQuiet(collider.Id, (hears & stays) == 0 && !collider.m_ProvidesContacts);
    }

    static int ScriptsOn(GameObject go)
    {
        go.GetComponents(s_scripts);
        int hears = 0;
        for (int i = 0; i < s_scripts.Count; i++)
        {
            if (s_scripts[i] is null) continue; // a missing script
            Type type = s_scripts[i].GetType();
            for (int m = 0; m <= (int)PhysicsMessage.TriggerExit; m++)
                if (MessageHandlers.Handles(type, (PhysicsMessage)m)) hears |= 1 << m;
        }
        s_scripts.Clear();
        return hears;
    }
}
