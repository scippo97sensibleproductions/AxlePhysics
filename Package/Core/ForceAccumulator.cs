using System;
using System.Collections.Generic;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Collects forces between steps in Unity's four force modes and hands them to Jolt once per step.</summary>
public sealed class ForceAccumulator
{
    struct Entry
    {
        public uint Body;
        public Vector3 Force;
        public Vector3 Torque;
        public Vector3 LinearChange;
        public Vector3 AngularChange;
        public bool Touched;
    }

    readonly WorldContext _context;
    readonly Entry[] _entries;
    readonly List<BodyId> _touched = new();

    public ForceAccumulator(WorldContext context)
    {
        _context = context ?? throw new ArgumentNullException(nameof(context));
        _entries = new Entry[context.Settings.MaxBodies];
    }

    public void AddForce(BodyId body, Vector3 force, ForceKind kind, float mass, float step)
    {
        if (force == Vector3.Zero || !body.IsValid) return;
        _context.ThrowIfStepping();
        ref Entry e = ref GetOrTouch(body);
        switch (kind)
        {
            case ForceKind.Force: e.Force += force; break;
            case ForceKind.Impulse: e.LinearChange += force / mass; break;
            case ForceKind.Acceleration: e.LinearChange += force * step; break;
            case ForceKind.VelocityChange: e.LinearChange += force; break;
        }
    }

    public void AddTorque(BodyId body, Vector3 torque, ForceKind kind, float step)
    {
        if (torque == Vector3.Zero || !body.IsValid) return;
        _context.ThrowIfStepping();
        ref Entry e = ref GetOrTouch(body);
        switch (kind)
        {
            case ForceKind.Force: e.Torque += torque; break;
            case ForceKind.Impulse: e.Torque += torque / step; break;
            case ForceKind.Acceleration: e.AngularChange += torque * step; break;
            case ForceKind.VelocityChange: e.AngularChange += torque; break;
        }
    }

    public void AddForceAtPosition(BodyId body, Vector3 force, Vector3 point, ForceKind kind, float mass, float step)
    {
        if (force == Vector3.Zero || !body.IsValid) return;
        _context.ThrowIfStepping();
        Vector3 newton = kind switch
        {
            ForceKind.Force => force,
            ForceKind.Acceleration => force * mass,
            ForceKind.Impulse => force / step,
            _ => force * mass / step,
        };
        Vector3 centre = JoltPhysics.BodyInterface_GetCenterOfMassPosition(_context.HitBodies, body.Value).ToNumerics();
        Vector3 torque = Vector3.Cross(point - centre, newton);
        ref Entry e = ref GetOrTouch(body);
        switch (kind)
        {
            case ForceKind.Force: e.Force += force; break;
            case ForceKind.Impulse: e.LinearChange += force / mass; break;
            case ForceKind.Acceleration: e.LinearChange += force * step; break;
            case ForceKind.VelocityChange: e.LinearChange += force; break;
        }
        e.Torque += torque;
    }

    /// <summary>Sum of the plain torques added since the last step, without impulses and velocity changes.</summary>
    public Vector3 GetTorque(BodyId body)
    {
        if (!body.IsValid || body.Index >= _entries.Length) return Vector3.Zero;
        ref Entry e = ref _entries[body.Index];
        return e.Body == body.Value && e.Touched ? e.Torque : Vector3.Zero;
    }

    public Vector3 GetForce(BodyId body, float mass, float step)
    {
        if (!body.IsValid || body.Index >= _entries.Length) return Vector3.Zero;
        ref Entry e = ref _entries[body.Index];
        if (e.Body != body.Value || !e.Touched) return Vector3.Zero;
        return e.Force + e.LinearChange * mass / step;
    }

    public void Clear(BodyId body)
    {
        if (!body.IsValid || body.Index >= _entries.Length) return;
        _context.ThrowIfStepping();
        ref Entry e = ref _entries[body.Index];
        if (e.Body != body.Value) return;
        e = default;
    }

    public void Flush()
    {
        _context.ThrowIfStepping();
        IntPtr bodies = _context.HitBodies;
        for (int i = 0; i < _touched.Count; i++)
        {
            BodyId body = _touched[i];
            ref Entry e = ref _entries[body.Index];
            if (e.Body != body.Value || !e.Touched) continue;
            Vector3 force = e.Force, torque = e.Torque, linear = e.LinearChange, angular = e.AngularChange;
            e = default;
            if (!JoltPhysics.BodyInterface_IsAdded(bodies, body.Value)) continue;
            if (JoltPhysics.BodyInterface_GetMotionType(bodies, body.Value) != MotionType.Dynamic) continue;
            if (force != Vector3.Zero || torque != Vector3.Zero)
                JoltPhysics.BodyInterface_AddForceAndTorque(bodies, body.Value, force.ToVec3(), torque.ToVec3());
            if (linear != Vector3.Zero || angular != Vector3.Zero)
                JoltPhysics.BodyInterface_AddLinearAndAngularVelocity(bodies, body.Value, linear.ToVec3(), angular.ToVec3());
            JoltPhysics.BodyInterface_ActivateBody(bodies, body.Value);
        }
        _touched.Clear();
    }

    ref Entry GetOrTouch(BodyId body)
    {
        ref Entry e = ref _entries[body.Index];
        if (e.Body != body.Value)
        {
            e = new Entry { Body = body.Value, Touched = true };
            _touched.Add(body);
        }
        else if (!e.Touched)
        {
            e.Touched = true;
            _touched.Add(body);
        }
        return ref e;
    }
}
