using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Forces, torques, point velocities and shape sweeps of a Rigidbody on Jolt.</summary>
public sealed partial class Rigidbody
{
    static readonly RayHit[] s_sweepBuffer = new RayHit[256];

    static ForceKind MapMode(ForceMode mode) => mode switch
    {
        ForceMode.Force => ForceKind.Force,
        ForceMode.Impulse => ForceKind.Impulse,
        ForceMode.VelocityChange => ForceKind.VelocityChange,
        ForceMode.Acceleration => ForceKind.Acceleration,
        _ => ForceKind.Force,
    };

    static bool Bad(float x, float y, float z) =>
        float.IsNaN(x) || float.IsNaN(y) || float.IsNaN(z) ||
        float.IsInfinity(x) || float.IsInfinity(y) || float.IsInfinity(z);

    static bool BadForce(Vector3 force, Component caller)
    {
        if (!Bad(force.x, force.y, force.z))
            return false;
        Debug.LogError("Force contains NaN or Infinity.", caller);
        return true;
    }

    bool TryGetBody(out BodyId body)
    {
        PhysicsRuntime.PrepareQuery();
        body = Host.Body;
        return body.IsValid && !m_IsKinematic;
    }

    float Mass => m_Mass >= 1e-7f && float.IsFinite(m_Mass) ? m_Mass : 1e-7f; // as ApplyTo gives it to the body

    public Vector3 GetPointVelocity(Vector3 worldPoint)
    {
        if (Bad(worldPoint.x, worldPoint.y, worldPoint.z))
        {
            Debug.LogError("worldPoint contains NaN or Infinity.", this);
            return Vector3.zero;
        }
        PhysicsRuntime.PrepareQuery();
        BodyId body = Host.Body;
        if (!body.IsValid || !PhysicsRuntime.Exists)
            return Vector3.zero;
        return PhysicsRuntime.World.Bodies.GetPointVelocity(body, worldPoint.ToCore()).ToUnity();
    }

    public Vector3 GetRelativePointVelocity(Vector3 relativePoint)
    {
        if (Bad(relativePoint.x, relativePoint.y, relativePoint.z))
        {
            Debug.LogError("relativePoint contains NaN or Infinity.", this);
            return Vector3.zero;
        }
        return GetPointVelocity(position + rotation * relativePoint);
    }

    public Vector3 GetAccumulatedForce()
    {
        return GetAccumulatedForce(PhysicsRuntime.StepSeconds);
    }

    public Vector3 GetAccumulatedForce(float step)
    {
        if (float.IsNaN(step) || step <= 0f)
        {
            if (float.IsNaN(step))
                Debug.LogError("step contains NaN.", this);
            return Vector3.zero;
        }
        PhysicsRuntime.PrepareQuery();
        BodyId body = Host.Body;
        if (!body.IsValid || !PhysicsRuntime.Exists)
            return Vector3.zero;
        return PhysicsRuntime.World.Forces.GetForce(body, Mass, step).ToUnity();
    }

    public Vector3 GetAccumulatedTorque()
    {
        PhysicsRuntime.PrepareQuery();
        BodyId body = Host.Body;
        if (!body.IsValid || !PhysicsRuntime.Exists)
            return Vector3.zero;
        return PhysicsRuntime.World.Forces.GetTorque(body).ToUnity();
    }

    public Vector3 GetAccumulatedTorque(float step)
    {
        // The accumulator's torque has no time scaling, so step is unused.
        return GetAccumulatedTorque();
    }

    public void AddForce(Vector3 force) => AddForce(force, ForceMode.Force);

    public void AddForce(Vector3 force, ForceMode mode)
    {
        if (BadForce(force, this))
            return;
        if (!TryGetBody(out BodyId body))
            return;
        PhysicsRuntime.World.Forces.AddForce(body, force.ToCore(), MapMode(mode), Mass, PhysicsRuntime.StepSeconds);
    }

    public void AddForce(float x, float y, float z, ForceMode mode) => AddForce(new Vector3(x, y, z), mode);

    public void AddForce(float x, float y, float z) => AddForce(new Vector3(x, y, z), ForceMode.Force);

    public void AddRelativeForce(Vector3 force) => AddRelativeForce(force, ForceMode.Force);

    public void AddRelativeForce(Vector3 force, ForceMode mode)
    {
        if (BadForce(force, this))
            return;
        AddForce(rotation * force, mode);
    }

    public void AddRelativeForce(float x, float y, float z, ForceMode mode) => AddRelativeForce(new Vector3(x, y, z), mode);

    public void AddRelativeForce(float x, float y, float z) => AddRelativeForce(new Vector3(x, y, z));

    public void AddTorque(Vector3 torque) => AddTorque(torque, ForceMode.Force);

    public void AddTorque(Vector3 torque, ForceMode mode)
    {
        if (BadForce(torque, this))
            return;
        if (!TryGetBody(out BodyId body))
            return;
        PhysicsRuntime.World.Forces.AddTorque(body, torque.ToCore(), MapMode(mode), PhysicsRuntime.StepSeconds);
    }

    public void AddTorque(float x, float y, float z, ForceMode mode) => AddTorque(new Vector3(x, y, z), mode);

    public void AddTorque(float x, float y, float z) => AddTorque(new Vector3(x, y, z));

    public void AddRelativeTorque(Vector3 torque) => AddRelativeTorque(torque, ForceMode.Force);

    public void AddRelativeTorque(Vector3 torque, ForceMode mode)
    {
        if (BadForce(torque, this))
            return;
        AddTorque(rotation * torque, mode);
    }

    public void AddRelativeTorque(float x, float y, float z, ForceMode mode) => AddRelativeTorque(new Vector3(x, y, z), mode);

    public void AddRelativeTorque(float x, float y, float z) => AddRelativeTorque(new Vector3(x, y, z));

    public void AddForceAtPosition(Vector3 force, Vector3 position) => AddForceAtPosition(force, position, ForceMode.Force);

    public void AddForceAtPosition(Vector3 force, Vector3 position, ForceMode mode)
    {
        if (Bad(force.x, force.y, force.z) || Bad(position.x, position.y, position.z))
        {
            Debug.LogError("force or position contains NaN or Infinity.", this);
            return;
        }
        if (!TryGetBody(out BodyId body))
            return;
        PhysicsRuntime.World.Forces.AddForceAtPosition(body, force.ToCore(), position.ToCore(), MapMode(mode), Mass, PhysicsRuntime.StepSeconds);
    }

    void AddExplosionForceInternal(float explosionForce, Vector3 explosionPosition, float explosionRadius, float upwardsModifier, ForceMode mode)
    {
        if (float.IsNaN(explosionForce) || float.IsInfinity(explosionForce) ||
            Bad(explosionPosition.x, explosionPosition.y, explosionPosition.z) ||
            float.IsNaN(explosionRadius) || !float.IsFinite(upwardsModifier))
        {
            Debug.LogError("AddExplosionForce arguments contain NaN or Infinity.", this);
            return;
        }
        if (!TryGetBody(out BodyId _))
            return;

        Bounds bounds = GetUnionBounds(out bool hasBounds);
        UnityEngine.Vector3 p;
        if (hasBounds && bounds.Contains(explosionPosition))
            p = worldCenterOfMass;
        else if (hasBounds)
            p = bounds.Nearest(explosionPosition);
        else
            p = position;
        Vector3 offset = p - explosionPosition;
        float d = offset.magnitude;

        if (explosionRadius > 0f && d > explosionRadius)
            return;

        float strength = explosionForce;
        if (explosionRadius > 0f)
            strength = explosionForce * (1f - d / explosionRadius);
        if (strength == 0f)
            return;

        Vector3 from = explosionPosition - Vector3.up * upwardsModifier;
        Vector3 dirVec = p - from;
        Vector3 direction = dirVec.sqrMagnitude > 1e-12f ? dirVec.normalized : Vector3.up;

        AddForceAtPosition(direction * strength, p, mode);
    }

    public void AddExplosionForce(float explosionForce, Vector3 explosionPosition, float explosionRadius, float upwardsModifier = 0f, ForceMode mode = ForceMode.Force)
        => AddExplosionForceInternal(explosionForce, explosionPosition, explosionRadius, upwardsModifier, mode);

    public void AddExplosionForce(float explosionForce, Vector3 explosionPosition, float explosionRadius, float upwardsModifier)
        => AddExplosionForceInternal(explosionForce, explosionPosition, explosionRadius, upwardsModifier, ForceMode.Force);

    public void AddExplosionForce(float explosionForce, Vector3 explosionPosition, float explosionRadius)
        => AddExplosionForceInternal(explosionForce, explosionPosition, explosionRadius, 0f, ForceMode.Force);

    Bounds GetUnionBounds(out bool found)
    {
        PhysicsRuntime.PrepareQuery();
        BodyHost host = Host;
        found = false;
        Bounds union = default;
        for (int i = 0; i < host.Colliders.Count; i++)
        {
            Collider collider = host.Colliders[i];
            if (collider == null || !collider.enabled || collider.m_IsTrigger)
                continue;
            Bounds b;
            if (!collider.TryGetShape(out IntPtr shape, out UnityEngine.Vector3 offset, out UnityEngine.Quaternion rotation))
                continue;
            Pose pose = Collider.ShapePose(collider.transform.position, collider.transform.rotation, offset, rotation);
            (System.Numerics.Vector3 min, System.Numerics.Vector3 max) = ShapeTools.Bounds(shape, pose);
            b = default;
            b.SetMinMax(min.ToUnity(), max.ToUnity());
            if (!found)
            {
                union = b;
                found = true;
            }
            else
            {
                union.Encapsulate(b);
            }
        }
        return union;
    }

    /// <summary>Closest point on the union of this body's non-trigger collider bounds; inside the bounds gives the position itself.</summary>
    public Vector3 ClosestPointOnBounds(Vector3 position)
    {
        Bounds union = GetUnionBounds(out bool found);
        if (!found)
            return transform.position;
        return union.Nearest(position);
    }

    bool IsConvex(Collider collider)
    {
        return !collider.IsConcave;
    }

    bool SweepAll(Vector3 direction, float maxDistance, QueryTriggerInteraction queryTriggerInteraction, bool single, out RaycastHit closest, out RaycastHit[] all)
    {
        closest = default;
        all = Array.Empty<RaycastHit>();
        if (direction.sqrMagnitude <= 0f || !float.IsFinite(direction.sqrMagnitude) || maxDistance <= 0f || float.IsNaN(maxDistance))
            return false;

        PhysicsRuntime.PrepareQuery();
        PhysicsWorld world = PhysicsRuntime.World;
        QueryFilter filter = Physics.Filter(Physics.AllLayers, queryTriggerInteraction);
        BodyHost host = Host;
        BodyId ownBody = host.Body;
        System.Numerics.Vector3 dir = direction.ToCore();

        bool any = false;
        float bestDist = float.PositiveInfinity;
        List<RaycastHit> list = single ? null : new List<RaycastHit>();

        for (int i = 0; i < host.Colliders.Count; i++)
        {
            Collider collider = host.Colliders[i];
            if (collider == null || !collider.enabled || collider.m_IsTrigger)
                continue;
            if (!IsConvex(collider))
                continue;
            if (!collider.TryGetShape(out IntPtr shape, out Vector3 offset, out Quaternion rotation))
                continue;
            Pose pose = Collider.ShapePose(collider.transform.position, collider.transform.rotation, offset, rotation);
            int count = SweepQueries.ShapeCastAll(world.Context, shape, pose, dir, maxDistance, filter, s_sweepBuffer);
            for (int h = 0; h < count; h++)
            {
                RayHit hit = s_sweepBuffer[h];
                if (hit.Body == ownBody)
                    continue;
                if (hit.Distance == 0f)
                    continue;
                if (single)
                {
                    if (hit.Distance < bestDist)
                    {
                        bestDist = hit.Distance;
                        closest = RaycastHit.From(in hit);
                        any = true;
                    }
                }
                else
                {
                    list.Add(RaycastHit.From(in hit));
                    any = true;
                }
            }
        }

        if (!any)
            return false;
        if (!single)
            all = list.ToArray();
        return true;
    }

    public bool SweepTest(Vector3 direction, out RaycastHit hitInfo, float maxDistance = Mathf.Infinity, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        hitInfo = default;
        if (SweepAll(direction, maxDistance, queryTriggerInteraction, single: true, out RaycastHit closest, out _))
        {
            hitInfo = closest;
            return true;
        }
        return false;
    }

    public bool SweepTest(Vector3 direction, out RaycastHit hitInfo)
        => SweepTest(direction, out hitInfo, Mathf.Infinity, QueryTriggerInteraction.UseGlobal);

    public RaycastHit[] SweepTestAll(Vector3 direction, float maxDistance = Mathf.Infinity, QueryTriggerInteraction queryTriggerInteraction = QueryTriggerInteraction.UseGlobal)
    {
        if (SweepAll(direction, maxDistance, queryTriggerInteraction, single: false, out _, out RaycastHit[] all))
        {
            if (all.Length > 128)
            {
                var trimmed = new RaycastHit[128];
                Array.Copy(all, trimmed, 128);
                return trimmed;
            }
            return all;
        }
        return Array.Empty<RaycastHit>();
    }

    public RaycastHit[] SweepTestAll(Vector3 direction, float maxDistance)
        => SweepTestAll(direction, maxDistance, QueryTriggerInteraction.UseGlobal);

    public RaycastHit[] SweepTestAll(Vector3 direction)
        => SweepTestAll(direction, Mathf.Infinity, QueryTriggerInteraction.UseGlobal);
}
