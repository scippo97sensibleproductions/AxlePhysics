using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Runs every registered wheel once per step, before the joint constraints are applied: rays first, then forces.</summary>
internal static class WheelSimulation
{
    const int HitsPerWheel = 16;

    static readonly List<WheelCollider> s_wheels = new();
    static readonly Dictionary<WheelCollider, int> s_index = new();
    static readonly List<WheelVehicle> s_vehicles = new();
    static readonly Dictionary<Rigidbody, WheelVehicle> s_vehicleByBody = new();

    struct Entry
    {
        public int Index;
        public WheelCollider Wheel;
        public WheelVehicle Vehicle;
        public Rigidbody Body;
        public BodyId BodyId;
        public Vector3 Start;
        public Vector3 Up;
        public float Radius, Distance;
        public int HitCount;
        public bool Grounded;
        public float HitDistance;
        public Vector3 Point, Normal;
        public Collider HitCollider;
        public BodyId HitBody;
        public bool HasOtherBody;
        public float Compression, RawCompression, CompressionSpeed;
        public float Load, ForwardForce, SidewaysForce, ForwardSlip, SidewaysSlip;
        public float ForwardSpeed, SidewaysSpeed;
        public Vector3 ForwardDir, RightDir;
        public Vector3 VehiclePointVelocity, OtherPointVelocity;
        public float SprungMass;
        public float Gravity;
        public int Substeps;
        public float Spin;
    }

    static Entry[] s_entries = new Entry[16];
    static Vector3[] s_starts = new Vector3[16];
    static Vector3[] s_dirs = new Vector3[16];
    static float[] s_lengths = new float[16];
    static RayHit[] s_rayHits;
    static int[] s_counts;
    static WorldContext s_context;

    static readonly Action<int, int> s_runBatch = RunBatch;

    internal static void Register(WheelCollider wheel)
    {
        if (wheel == null || s_index.ContainsKey(wheel)) return;
        s_index[wheel] = s_wheels.Count;
        s_wheels.Add(wheel);
        Rigidbody body = wheel.Host?.Rigidbody;
        if (body != null) JoinVehicle(wheel, body);
    }

    internal static void Unregister(WheelCollider wheel)
    {
        if (wheel is null) return;
        if (!RemoveWheel(wheel)) return;
        WheelVehicle vehicle = wheel.Vehicle;
        if (vehicle != null) LeaveVehicle(wheel, vehicle);
        wheel.Vehicle = null;
        wheel.Grounded = false;
        wheel.ShownCompression = 0f;
    }

    /// <summary>Forgets only what belonged to the destroyed world; wheels and vehicles stay registered.</summary>
    internal static void Clear()
    {
        Array.Clear(s_entries, 0, s_entries.Length);
        s_context = null;
        for (int i = 0; i < s_vehicles.Count; i++)
        {
            WheelVehicle vehicle = s_vehicles[i];
            vehicle.Active = false;
            vehicle.MassesDirty = true;
        }
    }

    static void Reindex()
    {
        s_index.Clear();
        for (int i = 0; i < s_wheels.Count; i++) s_index[s_wheels[i]] = i;
    }

    static bool RemoveWheel(WheelCollider wheel)
    {
        for (int i = s_wheels.Count - 1; i >= 0; i--)
        {
            if (!ReferenceEquals(s_wheels[i], wheel)) continue;
            s_index.Remove(wheel);
            int last = s_wheels.Count - 1;
            if (i != last)
            {
                WheelCollider moved = s_wheels[last];
                s_wheels[i] = moved;
                s_index[moved] = i;
            }
            s_wheels.RemoveAt(last);
            return true;
        }
        return false;
    }

    static void JoinVehicle(WheelCollider wheel, Rigidbody body)
    {
        WheelVehicle vehicle = wheel.Vehicle;
        if (vehicle != null) LeaveVehicle(wheel, vehicle);
        if (!s_vehicleByBody.TryGetValue(body, out vehicle))
        {
            vehicle = new WheelVehicle(body)
            {
                ExpansionLimited = wheel.m_SuspensionExpansionLimited,
                SubstepThreshold = wheel.m_SubstepThreshold,
                BelowSubsteps = wheel.m_BelowSubsteps,
                AboveSubsteps = wheel.m_AboveSubsteps,
            };
            s_vehicleByBody[body] = vehicle;
            s_vehicles.Add(vehicle);
        }
        else
        {
            if (wheel.ExpansionPending) vehicle.ExpansionLimited = wheel.m_SuspensionExpansionLimited;
            if (wheel.SubstepsPending)
            {
                vehicle.SubstepThreshold = wheel.m_SubstepThreshold;
                vehicle.BelowSubsteps = wheel.m_BelowSubsteps;
                vehicle.AboveSubsteps = wheel.m_AboveSubsteps;
            }
        }
        wheel.ExpansionPending = false;
        wheel.SubstepsPending = false;
        if (wheel.ExplicitMassPending)
        {
            vehicle.ExplicitMasses = true;
            wheel.ExplicitMassPending = false;
        }
        wheel.Vehicle = vehicle;
        vehicle.Wheels.Add(wheel);
        vehicle.MassesDirty = true;
    }

    static void LeaveVehicle(WheelCollider wheel, WheelVehicle vehicle)
    {
        wheel.Vehicle = null;
        vehicle.Wheels.Remove(wheel);
        wheel.m_SuspensionExpansionLimited = vehicle.ExpansionLimited;
        wheel.m_SubstepThreshold = vehicle.SubstepThreshold;
        wheel.m_BelowSubsteps = vehicle.BelowSubsteps;
        wheel.m_AboveSubsteps = vehicle.AboveSubsteps;
        wheel.ExpansionPending = false;
        wheel.SubstepsPending = false;
        if (vehicle.Wheels.Count == 0)
        {
            s_vehicles.Remove(vehicle);
            s_vehicleByBody.Remove(vehicle.Body);
        }
        else vehicle.MassesDirty = true;
    }

    internal static void Step(float seconds)
    {
        for (int i = s_wheels.Count - 1; i >= 0; i--)
        {
            WheelCollider wheel = s_wheels[i];
            if (wheel != null) continue;
            if (wheel is null)
            {
                s_wheels.RemoveAt(i);
                Reindex();
                continue;
            }
            Unregister(wheel);
        }
        if (s_wheels.Count == 0 || !PhysicsRuntime.Exists) return;
        if (seconds <= 0f || !float.IsFinite(seconds)) return;

        PhysicsWorld world = PhysicsRuntime.World;
        WorldContext context = world.Context;

        // Keep each wheel with the vehicle of its current Rigidbody, and its collider id and layer current.
        for (int i = 0; i < s_wheels.Count; i++)
        {
            WheelCollider wheel = s_wheels[i];
            Rigidbody body = wheel.Host?.Rigidbody;
            WheelVehicle vehicle = wheel.Vehicle;
            if (vehicle != null && (body == null || !ReferenceEquals(vehicle.Body, body)))
            {
                LeaveVehicle(wheel, vehicle);
                vehicle = null;
            }
            if (body != null && vehicle == null) JoinVehicle(wheel, body);
            if (wheel.Id.Value == 0)
            {
                PhysicsRuntime.AssignId(wheel);
                wheel.ApplyLayerOverride();
            }
            if (wheel.gameObject.layer != world.Colliders.LayerOf(wheel.Id))
                world.Colliders.SetFlags(wheel.Id, wheel.gameObject.layer, wheel.m_IsTrigger);
        }

        for (int v = 0; v < s_vehicles.Count; v++) s_vehicles[v].EnsureSprungMasses();
        for (int v = 0; v < s_vehicles.Count; v++) s_vehicles[v].Active = false;

        for (int v = 0; v < s_vehicles.Count; v++)
        {
            WheelVehicle vehicle = s_vehicles[v];
            Rigidbody body = vehicle.Body;
            if (body == null || body.m_IsKinematic) continue;
            BodyId bodyId = body.Host.Body;
            if (!bodyId.IsValid) continue;
            bool awake = world.Bodies.IsAwake(bodyId);
            if (!awake)
            {
                for (int w = 0; w < vehicle.Wheels.Count; w++)
                {
                    WheelCollider wheel = vehicle.Wheels[w];
                    if (wheel == null || !wheel.isActiveAndEnabled) continue;
                    if (wheel.m_MotorTorque != 0f || wheel.Spin != 0f) { awake = true; break; }
                }
                if (!awake) continue;
                world.Bodies.Wake(bodyId);
            }
            vehicle.Active = true;
        }

        EnsureEntries(s_wheels.Count);
        int count = 0;
        for (int i = 0; i < s_wheels.Count; i++)
        {
            WheelCollider wheel = s_wheels[i];
            WheelVehicle vehicle = wheel.Vehicle;
            if (vehicle == null || !vehicle.Active) continue;
            if (!wheel.enabled || !wheel.isActiveAndEnabled) continue;
            Rigidbody body = vehicle.Body;
            BodyId bodyId = body.Host.Body;
            if (!bodyId.IsValid) continue;
            Transform t = wheel.transform;
            float scaleY = MathF.Abs(t.lossyScale.y);
            float radius = Math.Max(wheel.m_Radius * scaleY, 0f);
            float distance = Math.Max(wheel.m_SuspensionDistance * scaleY, 0f);
            Vector3 start = t.TransformPoint(wheel.m_Center);
            Vector3 up = t.rotation * Vector3.up;
            if (!Finite(start) || !Finite(up) || up.sqrMagnitude <= 0f) continue;
            s_starts[count] = start;
            s_dirs[count] = -up;
            s_lengths[count] = distance + radius;
            System.Numerics.Vector3 vel = world.Bodies.GetVelocity(bodyId);
            float speed = MathF.Sqrt(vel.X * vel.X + vel.Y * vel.Y + vel.Z * vel.Z);
            int below = vehicle.BelowSubsteps < 1 ? 1 : vehicle.BelowSubsteps;
            int above = vehicle.AboveSubsteps < 1 ? 1 : vehicle.AboveSubsteps;
            int sub = speed < vehicle.SubstepThreshold ? below : above;
            if (sub < 1) sub = 1;
            if (sub > 32) sub = 32;
            s_entries[count] = new Entry
            {
                Index = count,
                Wheel = wheel,
                Vehicle = vehicle,
                Body = body,
                BodyId = bodyId,
                Start = start,
                Up = up,
                Radius = radius,
                Distance = distance,
                SprungMass = wheel.SprungMassValue,
                Gravity = body.m_UseGravity ? Physics.gravity.magnitude : 0f,
                Substeps = sub,
                Spin = wheel.Spin,
            };
            count++;
        }
        if (count == 0) return;

        if (count > 8) RunBatchRays(context, count);
        else RunDirectRays(context, count);

        for (int i = 0; i < count; i++)
        {
            ref Entry e = ref s_entries[i];
            ResolveHit(ref e, world);
        }

        for (int i = 0; i < count; i++)
        {
            ref Entry e = ref s_entries[i];
            StepWheel(ref e, seconds, world);
        }

        for (int i = 0; i < count; i++) s_entries[i] = default;
    }

    static bool Finite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);

    static Quaternion AxisAngle(Vector3 axis, float degrees)
    {
        float len = MathF.Sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
        if (len < 1e-9f || !float.IsFinite(len)) return Quaternion.identity;
        float half = degrees * 0.0087266463f;
        float s = MathF.Sin(half) / len;
        return new Quaternion(axis.x * s, axis.y * s, axis.z * s, MathF.Cos(half));
    }

    static void EnsureEntries(int needed)
    {
        if (s_entries.Length >= needed) return;
        int size = s_entries.Length;
        while (size < needed) size *= 2;
        Array.Resize(ref s_entries, size);
        Array.Resize(ref s_starts, size);
        Array.Resize(ref s_dirs, size);
        Array.Resize(ref s_lengths, size);
    }

    static void RunDirectRays(WorldContext context, int count)
    {
        var filter = new QueryFilter { Layers = 0xFFFFFFFFu, HitSensors = false, HitBackFaces = false };
        EnsureRayHits(count);
        for (int i = 0; i < count; i++)
        {
            int n = RayQueries.RaycastAll(context, s_starts[i].ToCore(), s_dirs[i].ToCore(), s_lengths[i], filter,
                s_rayHits.AsSpan(i * HitsPerWheel, HitsPerWheel));
            s_entries[i].HitCount = n;
        }
    }

    static void RunBatchRays(WorldContext context, int count)
    {
        EnsureRayHits(count);
        for (int i = 0; i < count; i++) s_entries[i].HitCount = 0;
        s_context = context;
        try { BatchRunner.s_ranges.Run(count, 4, s_runBatch); }
        finally
        {
            s_context = null;
            for (int i = 0; i < count; i++) s_entries[i].HitCount = s_counts[i];
        }
    }

    static void RunBatch(int start, int end)
    {
        WorldContext context = s_context;
        var filter = new QueryFilter { Layers = 0xFFFFFFFFu, HitSensors = false, HitBackFaces = false };
        for (int i = start; i < end; i++)
        {
            int n = RayQueries.RaycastAll(context, s_starts[i].ToCore(), s_dirs[i].ToCore(), s_lengths[i], filter,
                s_rayHits.AsSpan(i * HitsPerWheel, HitsPerWheel));
            s_counts[i] = n;
        }
    }

    static void EnsureRayHits(int wheelCount)
    {
        int needed = wheelCount * HitsPerWheel;
        if (s_rayHits == null || s_rayHits.Length < needed)
        {
            int size = 16 * HitsPerWheel;
            while (size < needed) size *= 2;
            s_rayHits = new RayHit[size];
        }
        if (s_counts == null || s_counts.Length < wheelCount)
        {
            int size = 16;
            while (size < wheelCount) size *= 2;
            s_counts = new int[size];
        }
    }

    static void ResolveHit(ref Entry e, PhysicsWorld world)
    {
        e.Grounded = false;
        e.RawCompression = 0f;
        e.Compression = 0f;
        e.CompressionSpeed = 0f;
        int entryIndex = e.Index;
        int baseIndex = entryIndex * HitsPerWheel;
        int count = e.HitCount;
        float best = float.PositiveInfinity;
        RayHit bestHit = default;
        bool found = false;
        for (int j = 0; j < count; j++)
        {
            RayHit h = s_rayHits[baseIndex + j];
            if (h.Collider.Value == 0 || !h.Body.IsValid) continue;
            if (h.Body == e.BodyId) continue;
            Collider other = PhysicsRuntime.Find(h.Collider);
            if (other == null) continue;
            if (ReferenceEquals(other.Host, e.Wheel.Host)) continue;
            if (!MayCollide(e.Wheel, other, world)) continue;
            if (h.Distance < best)
            {
                best = h.Distance;
                bestHit = h;
                found = true;
            }
        }
        if (!found) return;
        e.Grounded = true;
        e.HitDistance = bestHit.Distance;
        e.Point = bestHit.Point.ToUnity();
        e.Normal = bestHit.Normal.ToUnity();
        e.HitCollider = PhysicsRuntime.Find(bestHit.Collider);
        e.HitBody = bestHit.Body;
        e.HasOtherBody = e.HitCollider != null && e.HitCollider.Host != null;
        float raw = e.Distance - (bestHit.Distance - e.Radius);
        e.RawCompression = raw;
        e.Compression = raw < 0f ? 0f : (raw > e.Distance ? e.Distance : raw);
    }

    static bool MayCollide(WheelCollider wheel, Collider other, PhysicsWorld world)
    {
        if (other.m_IsTrigger) return false;
        if (PhysicsRuntime.Exists)
        {
            if (world.Ignored.IsIgnored(wheel.Id, other.Id)) return false;
            ColliderTable table = world.Colliders;
            int layerA = table.LayerOf(wheel.Id);
            int layerB = table.LayerOf(other.Id);
            if (!world.Ignored.Overrides.Collides(world.Context.Layers, wheel.Id, layerA, other.Id, layerB)) return false;
        }
        return true;
    }

    static void StepWheel(ref Entry e, float seconds, PhysicsWorld world)
    {
        WheelCollider wheel = e.Wheel;
        Rigidbody body = e.Body;
        Transform t = wheel.transform;

        if (e.Grounded)
        {
            var bodies = world.Bodies;
            e.VehiclePointVelocity = bodies.GetPointVelocity(e.BodyId, e.Point.ToCore()).ToUnity();
            e.OtherPointVelocity = e.HasOtherBody ? bodies.GetPointVelocity(e.HitBody, e.Point.ToCore()).ToUnity() : Vector3.zero;
            Vector3 rel = e.VehiclePointVelocity - e.OtherPointVelocity;
            e.CompressionSpeed = -Vector3.Dot(rel, e.Up);
            Quaternion steerQ = AxisAngle(e.Up, wheel.m_SteerAngle);
            Vector3 fwdSteered = steerQ * (t.rotation * Vector3.forward);
            Vector3 rightSteered = steerQ * (t.rotation * Vector3.right);
            Vector3 n = e.Normal;
            float nl = n.magnitude;
            n = nl > 1e-6f ? n / nl : Vector3.up;
            e.Normal = n;
            Vector3 fwd = fwdSteered - n * Vector3.Dot(fwdSteered, n);
            Vector3 right = rightSteered - n * Vector3.Dot(rightSteered, n);
            if (fwd.sqrMagnitude > 1e-12f) fwd.Normalize(); else fwd = Vector3.zero;
            if (right.sqrMagnitude > 1e-12f) right.Normalize(); else right = Vector3.zero;
            // Keep right-handed: sideways points along the body's right when the wheel points forward.
            if (Vector3.Dot(Vector3.Cross(n, fwd), right) < 0f) right = -right;
            e.ForwardDir = fwd;
            e.RightDir = right;
            e.ForwardSpeed = Vector3.Dot(rel, fwd);
            e.SidewaysSpeed = Vector3.Dot(rel, right);
        }
        else
        {
            e.ForwardDir = Vector3.zero;
            e.RightDir = Vector3.zero;
            e.ForwardSpeed = 0f;
            e.SidewaysSpeed = 0f;
            e.CompressionSpeed = 0f;
        }

        float spring = wheel.m_SuspensionSpring.spring;
        bool unloaded = false;
        if (e.Grounded && e.Vehicle.ExpansionLimited && e.CompressionSpeed < 0f)
        {
            float needed = -e.CompressionSpeed * seconds;
            float reachable = 0.5f * MathF.Max(0f, spring * e.Compression) / MathF.Max(wheel.m_Mass, 0.001f) * seconds * seconds;
            unloaded = needed > reachable;
        }

        var settings = new WheelSettings
        {
            Radius = e.Radius,
            Mass = wheel.m_Mass,
            DampingRate = wheel.m_WheelDampingRate,
            SuspensionDistance = e.Distance,
            Spring = spring,
            Damper = wheel.m_SuspensionSpring.damper,
            TargetPosition = wheel.m_SuspensionSpring.targetPosition,
            Forward = wheel.m_ForwardFriction.ToCore(),
            Sideways = wheel.m_SidewaysFriction.ToCore(),
        };
        var input = new WheelInput
        {
            Contact = e.Grounded && !unloaded,
            Compression = e.Compression,
            CompressionSpeed = e.CompressionSpeed,
            SprungMass = e.SprungMass,
            Gravity = e.Gravity,
            ForwardSpeed = e.ForwardSpeed,
            SidewaysSpeed = e.SidewaysSpeed,
            MotorTorque = wheel.m_MotorTorque,
            BrakeTorque = wheel.m_BrakeTorque,
            DeltaTime = seconds,
            Substeps = e.Substeps,
        };
        WheelResult result = WheelModel.Step(in settings, in input, ref e.Spin);
        e.Load = result.Load;
        e.ForwardForce = result.ForwardForce;
        e.SidewaysForce = result.SidewaysForce;
        e.ForwardSlip = result.ForwardSlip;
        e.SidewaysSlip = result.SidewaysSlip;

        float stopForce = 0f;
        if (e.Grounded && !unloaded && e.RawCompression > e.Distance)
        {
            float excess = e.RawCompression - e.Distance;
            float dt = seconds;
            stopForce = excess * e.SprungMass * 0.2f / (dt * dt) + MathF.Max(e.CompressionSpeed, 0f) * e.SprungMass * 0.5f / dt;
            if (stopForce < 0f || !float.IsFinite(stopForce)) stopForce = 0f;
        }
        float totalLoad = e.Load + stopForce;

        if (e.Grounded)
        {
            // Base of the resting wheel, lowered by the radius, then raised by forceAppPointDistance.
            Vector3 resting = e.Start - e.Up * (e.Distance * (1f - wheel.m_SuspensionSpring.targetPosition) + e.Radius);
            Vector3 appPoint = resting + e.Up * wheel.m_ForceAppPointDistance;
            Vector3 force = e.Normal * totalLoad + e.ForwardDir * e.ForwardForce + e.RightDir * e.SidewaysForce;
            if (Finite(force) && force.sqrMagnitude > 0f)
            {
                body.AddForceAtPosition(force, appPoint, ForceMode.Force);
                if (e.HasOtherBody && e.HitCollider != null && e.HitCollider.Host?.Rigidbody is { } otherBody && !otherBody.m_IsKinematic)
                    otherBody.AddForceAtPosition(-force, e.Point, ForceMode.Force);
            }
        }

        wheel.Spin = e.Spin;
        float omegaDeg = e.Spin * 57.29578f;
        float rolled = wheel.RolledAngle + omegaDeg * seconds;
        rolled %= 360f;
        if (rolled < 0f) rolled += 360f;
        wheel.RolledAngle = rolled;

        wheel.ShownCompression = e.Grounded ? e.Compression : 0f;
        wheel.Compression = e.Compression;
        wheel.Grounded = e.Grounded;
        wheel.Hit = new WheelHit
        {
            collider = e.HitCollider,
            point = e.Point,
            normal = e.Normal,
            forwardDir = e.ForwardDir,
            sidewaysDir = e.RightDir,
            force = totalLoad,
            forwardSlip = e.ForwardSlip,
            sidewaysSlip = e.SidewaysSlip,
        };
    }
}
