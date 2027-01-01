using System;

namespace AxlePhysics;

/// <summary>Pacejka-like tyre curve: rises to an extremum, then settles to an asymptote.</summary>
public struct FrictionCurve
{
    public float ExtremumSlip;
    public float ExtremumValue;
    public float AsymptoteSlip;
    public float AsymptoteValue;
    public float Stiffness;

    /// <summary>Evaluate for slip &gt;= 0 (negative input is treated as 0), times <see cref="Stiffness"/>.</summary>
    public float Evaluate(float slip)
    {
        if (slip <= 0f || float.IsNaN(slip)) return 0f;
        float eSlip = Math.Max(ExtremumSlip, 1e-4f);
        float aSlip = Math.Max(AsymptoteSlip, eSlip + 1e-4f);
        float value;
        if (slip <= eSlip)
        {
            // Cubic Hermite from (0,0) to the extremum point, flat at the extremum.
            // Origin slope 2*EV/ES (2*EV w.r.t. t) keeps it below the extremum.
            float t = slip / eSlip;
            float t2 = t * t;
            float h10 = t2 * t - 2f * t2 + t;
            float h01 = -2f * t2 * t + 3f * t2;
            value = h10 * 2f * ExtremumValue + h01 * ExtremumValue;
        }
        else if (slip >= aSlip)
        {
            value = AsymptoteValue;
        }
        else
        {
            // Cubic Hermite from the extremum to the asymptote, flat at both ends.
            float t = (slip - eSlip) / (aSlip - eSlip);
            float t2 = t * t;
            float h01 = -2f * t2 * t + 3f * t2;
            value = (1f - h01) * ExtremumValue + h01 * AsymptoteValue;
        }
        return value * Stiffness;
    }
}

/// <summary>Static data of one vehicle wheel.</summary>
public struct WheelSettings
{
    public float Radius;
    public float Mass;
    public float DampingRate;
    public float SuspensionDistance;
    public float Spring;
    public float Damper;
    public float TargetPosition;
    public FrictionCurve Forward;
    public FrictionCurve Sideways;
}

/// <summary>Inputs of one step. Compression is 0 fully extended to SuspensionDistance fully compressed.</summary>
public struct WheelInput
{
    public bool Contact;
    public float Compression;
    public float CompressionSpeed;
    public float SprungMass;
    public float Gravity;
    public float ForwardSpeed;
    public float SidewaysSpeed;
    public float MotorTorque;
    public float BrakeTorque;
    public float DeltaTime;
    public int Substeps;
}

/// <summary>Average forces over the step and the last-substep slips. ForwardSlip: accelerating negative, braking positive.</summary>
public struct WheelResult
{
    public float Load;
    public float ForwardForce;
    public float SidewaysForce;
    public float ForwardSlip;
    public float SidewaysSlip;
}

/// <summary>Pure maths of one wheel: suspension load plus tyre and spin forces, per step.</summary>
public static class WheelModel
{
    static float Clean(float x) => float.IsFinite(x) ? x : 0f;

    public static WheelResult Step(in WheelSettings s, in WheelInput i, ref float spin)
    {
        float dt = float.IsFinite(i.DeltaTime) && i.DeltaTime > 0f ? i.DeltaTime : 0f;
        float radius = Math.Max(Clean(s.Radius), 1e-3f);
        float mass = Math.Max(Clean(s.Mass), 1e-3f);
        float inertia = 0.5f * mass * radius * radius;
        spin = Clean(spin);

        var result = new WheelResult();
        float sprungMass = Clean(i.SprungMass);
        if (sprungMass < 0f) sprungMass = 0f;

        if (dt <= 0f)
        {
            // DeltaTime 0: spin unchanged, forces 0. Load still follows the suspension formula.
            if (i.Contact)
                result.Load = ComputeLoad(in s, in i, sprungMass);
            return result;
        }

        int substeps = i.Substeps;
        if (substeps < 1) substeps = 1;
        if (substeps > 32) substeps = 32;
        float h = dt / substeps;

        float load = 0f;
        if (i.Contact)
            load = ComputeLoad(in s, in i, sprungMass);
        result.Load = load;

        float v = Clean(i.ForwardSpeed);
        float u = Clean(i.SidewaysSpeed);
        float motor = Clean(i.MotorTorque);
        float brake = Math.Max(Clean(i.BrakeTorque), 0f);
        float dampingRate = Clean(s.DampingRate);

        float sumFx = 0f;
        float sumFy = 0f;
        float lastForwardSlip = 0f;
        float lastSidewaysSlip = 0f;

        for (int k = 0; k < substeps; k++)
        {
            // 1. Motor, then damping (implicit).
            spin += motor / inertia * h;
            spin *= 1f / (1f + dampingRate / inertia * h);
            spin = Clean(spin);

            float fx = 0f;
            float fy = 0f;
            float slipF = 0f;
            float slipS = 0f;

            if (load > 0f && sprungMass > 0f)
            {
                float rimSpeed = spin * radius;

                // 2. Forward slip.
                float denomF = Math.Max(MathF.Abs(v), Math.Max(MathF.Abs(rimSpeed), 1f));
                slipF = (rimSpeed - v) / denomF;

                // 3. Forward force, limited so the slip speed reaches zero within this substep.
                float fxMag = load * s.Forward.Evaluate(MathF.Abs(slipF));
                if (fxMag < 0f) fxMag = 0f;
                float limit;
                if (spin == 0f)
                {
                    // 5. Held wheel: brake holds the car.
                    limit = MathF.Abs(v) * sprungMass / h;
                }
                else
                {
                    limit = MathF.Abs(rimSpeed - v) / (h * (1f / sprungMass + radius * radius / inertia));
                }
                if (fxMag > limit) fxMag = limit;
                fx = slipF >= 0f ? fxMag : -fxMag;

                // 6. Sideways slip and force (against the sideways motion).
                float denomS = Math.Max(MathF.Abs(v), 1f);
                slipS = MathF.Atan2(MathF.Abs(u), denomS);
                float fyMag = load * s.Sideways.Evaluate(slipS);
                if (fyMag < 0f) fyMag = 0f;
                float limitY = sprungMass * MathF.Abs(u) / h;
                if (fyMag > limitY) fyMag = limitY;
                fy = u >= 0f ? -fyMag : fyMag;

                // 7. Combined-slip ellipse.
                float maxX = load * s.Forward.ExtremumValue * s.Forward.Stiffness;
                float maxY = load * s.Sideways.ExtremumValue * s.Sideways.Stiffness;
                if (maxX > 0f || maxY > 0f)
                {
                    float nx = maxX > 0f ? fx / maxX : 0f;
                    float ny = maxY > 0f ? fy / maxY : 0f;
                    float e = MathF.Sqrt(nx * nx + ny * ny);
                    if (e > 1f)
                    {
                        fx /= e;
                        fy /= e;
                    }
                }
                else
                {
                    fx = 0f;
                    fy = 0f;
                }
                if (maxX <= 0f) fx = 0f;
                if (maxY <= 0f) fy = 0f;
            }

            // 4. Wheel reaction, then brake (never past zero).
            spin -= fx * radius / inertia * h;
            spin = Clean(spin);
            ApplyBrake(ref spin, brake, inertia, h);

            // Advance the speeds with this substep's forces (second half of rules 2 and 6).
            if (sprungMass > 0f)
            {
                v += fx / sprungMass * h;
                u += fy / sprungMass * h;
            }
            v = Clean(v);
            u = Clean(u);

            sumFx += fx;
            sumFy += fy;
            lastForwardSlip = -slipF; // Unity reports accelerating negative.
            lastSidewaysSlip = u < 0f ? -slipS : u > 0f ? slipS : 0f;
        }

        result.ForwardForce = Clean(sumFx / substeps);
        result.SidewaysForce = Clean(sumFy / substeps);
        result.ForwardSlip = Clean(lastForwardSlip);
        result.SidewaysSlip = Clean(lastSidewaysSlip);
        return result;
    }

    static float ComputeLoad(in WheelSettings s, in WheelInput i, float sprungMass)
    {
        float load = sprungMass * i.Gravity
                   + s.Spring * (i.Compression - s.TargetPosition * s.SuspensionDistance)
                   + s.Damper * i.CompressionSpeed;
        if (float.IsNaN(load) || load < 0f) return 0f;
        if (float.IsPositiveInfinity(load)) return 0f;
        return load;
    }

    static void ApplyBrake(ref float spin, float brakeTorque, float inertia, float h)
    {
        if (spin == 0f || brakeTorque <= 0f) return;
        float decel = brakeTorque / inertia * h;
        if (spin > 0f) spin = spin <= decel ? 0f : spin - decel;
        else spin = -spin <= decel ? 0f : spin + decel;
    }
}
