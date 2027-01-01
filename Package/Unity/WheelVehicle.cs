using System;
using System.Collections.Generic;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>One Rigidbody's wheels: the settings they share and the sprung-mass solver.</summary>
internal sealed class WheelVehicle
{
    public readonly Rigidbody Body;
    public readonly List<WheelCollider> Wheels = new();
    public bool ExplicitMasses;
    public bool ExpansionLimited;
    public float SubstepThreshold = 5f;
    public int BelowSubsteps = 5;
    public int AboveSubsteps = 5;
    public bool MassesDirty = true;
    /// <summary>Set for a step while the body is awake or was woken by a wheel.</summary>
    public bool Active;

    bool _computed;
    float _lastMass;
    Vector3 _lastCenterOfMass;
    float[] _xs = new float[16];
    float[] _zs = new float[16];
    float[] _shares = new float[16];

    public WheelVehicle(Rigidbody body) { Body = body; }

    public void ResetSprungMasses()
    {
        ExplicitMasses = false;
        MassesDirty = true;
        EnsureSprungMasses();
    }

    public void EnsureSprungMasses()
    {
        if (ExplicitMasses) return;
        Rigidbody body = Body;
        if (body == null) return;
        int count = Wheels.Count;
        if (count == 0) return;
        float total = body.m_Mass > 0f && float.IsFinite(body.m_Mass) ? body.m_Mass : 0f;
        Vector3 com = body.centerOfMass;
        if (!MassesDirty && _computed && _lastMass == total
            && _lastCenterOfMass.x == com.x && _lastCenterOfMass.y == com.y && _lastCenterOfMass.z == com.z) return;
        MassesDirty = false;
        _computed = true;
        _lastMass = total;
        _lastCenterOfMass = com;

        if (count < 3)
        {
            float share = total / count;
            for (int i = 0; i < count; i++) Wheels[i].SprungMassValue = share;
            return;
        }
        EnsureBuffers(count);

        Quaternion rot = body.rotation;
        Vector3 comWorld = body.position + rot * com;
        Quaternion invBody = rot.Inverted();
        float sx = 0f, sz = 0f, sxx = 0f, sxz = 0f, szz = 0f;
        for (int i = 0; i < count; i++)
        {
            WheelCollider wheel = Wheels[i];
            Vector3 point = wheel.transform.TransformPoint(wheel.m_Center);
            Vector3 local = invBody * (point - comWorld);
            _xs[i] = local.x;
            _zs[i] = local.z;
            sx += local.x; sz += local.z;
            sxx += local.x * local.x; sxz += local.x * local.z; szz += local.z * local.z;
        }
        float n = count;
        float a00 = n, a01 = sx, a02 = sz, a10 = sx, a11 = sxx, a12 = sxz, a20 = sz, a21 = sxz, a22 = szz;
        float det = a00 * (a11 * a22 - a12 * a21) - a01 * (a10 * a22 - a12 * a20) + a02 * (a10 * a21 - a11 * a20);
        if (MathF.Abs(det) < 1e-9f)
        {
            float share = total / n;
            for (int i = 0; i < count; i++) Wheels[i].SprungMassValue = share;
            return;
        }
        // Cramer solve for A * sol = (total, 0, 0): sum, x and z moments.
        float s0 = (a11 * a22 - a12 * a21) * total / det;
        float s1 = (a12 * a20 - a10 * a22) * total / det;
        float s2 = (a10 * a21 - a11 * a20) * total / det;
        float clampedSum = 0f;
        for (int i = 0; i < count; i++)
        {
            float m = s0 + s1 * _xs[i] + s2 * _zs[i];
            if (m < 0f) m = 0f;
            _shares[i] = m;
            clampedSum += m;
        }
        if (clampedSum > 1e-9f && total > 0f)
        {
            float scale = total / clampedSum;
            for (int i = 0; i < count; i++) _shares[i] *= scale;
        }
        else if (clampedSum <= 1e-9f && total > 0f)
        {
            float share = total / n;
            for (int i = 0; i < count; i++) _shares[i] = share;
        }
        for (int i = 0; i < count; i++) Wheels[i].SprungMassValue = _shares[i];
    }

    void EnsureBuffers(int needed)
    {
        if (_xs.Length >= needed) return;
        int size = _xs.Length;
        while (size < needed) size *= 2;
        Array.Resize(ref _xs, size);
        Array.Resize(ref _zs, size);
        Array.Resize(ref _shares, size);
    }
}
