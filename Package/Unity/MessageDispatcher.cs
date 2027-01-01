using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;



/// <summary>Calls OnCollision... and OnTrigger... on scripts after a step.</summary>
internal static class MessageDispatcher
{
    static readonly List<MonoBehaviour> ReceiverList = new();
    static readonly List<MonoBehaviour> ReceiverListOther = new();
    static Collision SharedCollision;

    /// <summary>Sends every change in <paramref name="world"/> to both sides. The change list is stable for the whole dispatch; handlers may destroy or disable anything.</summary>
    public static void Dispatch(PhysicsWorld world)
    {
        if (world == null) return;
        if (!Physics.invokeCollisionCallbacks) return;
        IReadOnlyList<ContactChange> changes = world.Changes;
        bool reuse = Physics.reuseCollisionCallbacks;
        if (SharedCollision == null) SharedCollision = new Collision();
        bool prev = PhysicsRuntime.Dispatching;
        PhysicsRuntime.Dispatching = true;
        ContactListeners.Renew();
        try
        {
            for (int i = 0; i < changes.Count; i++)
            {
                ContactChange change = changes[i];
                switch (change.Phase)
                {
                    case ContactPhase.Enter:
                        if (change.Sensor) SendTriggerBoth(world, change, PhysicsMessage.TriggerEnter, reuse);
                        else SendCollisionBoth(world, change, PhysicsMessage.CollisionEnter, reuse);
                        break;
                    case ContactPhase.Stay:
                        if (change.Sensor)
                        {
                            if (!Physics.generateOnTriggerStayEvents) break;
                            SendTriggerBoth(world, change, PhysicsMessage.TriggerStay, reuse);
                        }
                        else SendCollisionBoth(world, change, PhysicsMessage.CollisionStay, reuse);
                        break;
                    case ContactPhase.Exit:
                        if (change.Sensor) SendTriggerBoth(world, change, PhysicsMessage.TriggerExit, reuse);
                        else SendCollisionBoth(world, change, PhysicsMessage.CollisionExit, reuse);
                        break;
                }
            }
        }
        finally { PhysicsRuntime.Dispatching = prev; }
    }

    static void SendCollisionBoth(PhysicsWorld world, ContactChange change, PhysicsMessage msg, bool reuse)
    {
        SendToSide(world, change, msg, reuse, true);
        SendToSide(world, change, msg, reuse, false);
    }

    static void SendTriggerBoth(PhysicsWorld world, ContactChange change, PhysicsMessage msg, bool reuse)
    {
        SendToSide(world, change, msg, reuse, true);
        SendToSide(world, change, msg, reuse, false);
    }

    static void SendToSide(PhysicsWorld world, ContactChange change, PhysicsMessage msg, bool reuse, bool sideA)
    {
        bool isTrigger = msg == PhysicsMessage.TriggerEnter || msg == PhysicsMessage.TriggerStay || msg == PhysicsMessage.TriggerExit;
        ColliderId selfId = sideA ? change.A : change.B;
        ColliderId otherId = sideA ? change.B : change.A;
        bool flipped = !sideA;

        if (!TryGetLive(world, selfId, out Collider self)) return;
        if (!ContactListeners.Hears(world, self, msg)) return;
        if (!TryGetLive(world, otherId, out Collider other)) return;

        if (isTrigger)
        {
            CollectReceivers(self, ReceiverList);
            for (int i = 0; i < ReceiverList.Count; i++)
            {
                MonoBehaviour script = ReceiverList[i];
                if (script == null) continue;
                if (script.gameObject == null || !script.gameObject.activeInHierarchy) continue;
                if (script.GetType() == null) continue;
                if (!MessageHandlers.Handles(script.GetType(), msg)) continue;
                if (!TryGetLive(world, selfId, out _)) return;
                if (!TryGetLive(world, otherId, out Collider otherNow)) return;
                if (script == null) continue;
                if (script.gameObject == null || !script.gameObject.activeInHierarchy) continue;
                try { MessageHandlers.Send(script, msg, otherNow); ContactListeners.Renew(); }
                catch (Exception ex) { Debug.LogException(ex, script); }
            }
        }
        else
        {
            bool hasRecord = change.RecordIndex >= 0;
            // Validate the record index before touching it; a missing record is treated as exit-style.
            ContactRecord record = default;
            if (hasRecord)
            {
                try { record = world.Record(change.RecordIndex); }
                catch { hasRecord = false; }
            }
            CollectReceivers(self, ReceiverList);
            for (int i = 0; i < ReceiverList.Count; i++)
            {
                MonoBehaviour script = ReceiverList[i];
                if (script == null) continue;
                if (script.gameObject == null || !script.gameObject.activeInHierarchy) continue;
                if (script.GetType() == null) continue;
                if (!MessageHandlers.Handles(script.GetType(), msg)) continue;
                if (!TryGetLive(world, selfId, out _)) return;
                if (!TryGetLive(world, otherId, out Collider otherNow)) return;
                if (script == null) continue;
                if (script.gameObject == null || !script.gameObject.activeInHierarchy) continue;
                Collision col = reuse ? SharedCollision : new Collision();
                col.Fill(record, hasRecord, self, otherNow, flipped);
                try { MessageHandlers.Send(script, msg, col); ContactListeners.Renew(); }
                catch (Exception ex) { Debug.LogException(ex, script); }
            }
        }
    }

    static void CollectReceivers(Collider self, List<MonoBehaviour> list)
    {
        list.Clear();
        if (self == null) return;
        GameObject go = self.gameObject;
        if (go == null || !go.activeInHierarchy) return;
        go.GetComponents(list);
        Rigidbody rb = self.Host != null ? self.Host.Rigidbody : null;
        if (rb != null)
        {
            GameObject rbGo = rb.gameObject;
            if (rbGo != null && rbGo != go && rbGo.activeInHierarchy)
            {
                rbGo.GetComponents(ReceiverListOther);
                for (int i = 0; i < ReceiverListOther.Count; i++)
                {
                    MonoBehaviour s = ReceiverListOther[i];
                    bool dup = false;
                    for (int j = 0; j < list.Count; j++) if (ReferenceEquals(list[j], s)) { dup = true; break; }
                    if (!dup) list.Add(s);
                }
            }
        }
    }

    static bool TryGetLive(PhysicsWorld world, ColliderId id, out Collider c)
    {
        c = null;
        if (world == null) return false;
        c = PhysicsRuntime.Find(id);
        if (c == null) return false; // also when destroyed
        if (c.Host == null) return false;
        return true;
    }
}
