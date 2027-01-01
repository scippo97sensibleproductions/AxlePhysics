using System;
using System.Threading;
using Xunit;

namespace AxlePhysics.Tests;

[Collection("Serial")]
public class WheelModelTests
{
    static WheelSettings Settings(float target = 0.3f, float damping = 0f)
    {
        return new WheelSettings
        {
            Radius = 0.35f,
            Mass = 20f,
            DampingRate = damping,
            SuspensionDistance = 0.4f,
            Spring = 20000f,
            Damper = 0f,
            TargetPosition = target,
            Forward = new FrictionCurve { ExtremumSlip = 0.1f, ExtremumValue = 1f, AsymptoteSlip = 0.5f, AsymptoteValue = 0.8f, Stiffness = 1f },
            Sideways = new FrictionCurve { ExtremumSlip = 0.2f, ExtremumValue = 1f, AsymptoteSlip = 0.6f, AsymptoteValue = 0.9f, Stiffness = 1f },
        };
    }

    static WheelInput Input(float v = 0f, float u = 0f, float motor = 0f, float brake = 0f, float dt = 0.02f, int substeps = 5, float compression = 0.12f, float sprung = 400f)
    {
        return new WheelInput
        {
            Contact = true,
            Compression = compression,
            CompressionSpeed = 0f,
            SprungMass = sprung,
            Gravity = 9.81f,
            ForwardSpeed = v,
            SidewaysSpeed = u,
            MotorTorque = motor,
            BrakeTorque = brake,
            DeltaTime = dt,
            Substeps = substeps,
        };
    }

    // One wheel carrying 400 kg; the spring holds the load at the weight at rest.
    // Returns the force applied during the step; the caller advances v and u with it.
    static float StepSim(ref float spin, ref float v, ref float u, WheelSettings s, WheelInput i, out WheelResult r)
    {
        i.ForwardSpeed = v;
        i.SidewaysSpeed = u;
        r = WheelModel.Step(in s, in i, ref spin);
        v += r.ForwardForce / i.SprungMass * i.DeltaTime;
        u += r.SidewaysForce / i.SprungMass * i.DeltaTime;
        return r.ForwardForce;
    }

    [Fact]
    public void CurveHitsExtremumAndAsymptoteAndIsMonotoneUpToExtremum()
    {
        var c = new FrictionCurve { ExtremumSlip = 0.1f, ExtremumValue = 1f, AsymptoteSlip = 0.5f, AsymptoteValue = 0.8f, Stiffness = 1.5f };
        Assert.Equal(0f, c.Evaluate(0f), precision: 6);
        Assert.Equal(1.5f, c.Evaluate(0.1f), precision: 5);
        Assert.Equal(1.2f, c.Evaluate(0.5f), precision: 5);
        Assert.Equal(1.2f, c.Evaluate(2f), precision: 5);
        float prev = -1f;
        for (int k = 0; k <= 200; k++)
        {
            float slip = 0.1f * k / 200f;
            float val = c.Evaluate(slip);
            Assert.True(val >= prev - 1e-6f, $"not monotone at {slip}: {val} < {prev}");
            Assert.True(val <= 1.5f + 1e-5f, $"overshoot at {slip}: {val}");
            prev = val;
        }
        // Beyond the asymptote the curve is flat.
        Assert.Equal(c.Evaluate(1f), c.Evaluate(3f), precision: 6);
    }

    [Fact]
    public void CurveDegenerateSlipsGiveNoNaN()
    {
        var c = new FrictionCurve { ExtremumSlip = 0f, ExtremumValue = 1f, AsymptoteSlip = 0f, AsymptoteValue = 0.5f, Stiffness = 1f };
        Assert.True(float.IsFinite(c.Evaluate(0f)));
        Assert.True(float.IsFinite(c.Evaluate(-1f)));
        Assert.True(float.IsFinite(c.Evaluate(0.001f)));
        Assert.True(float.IsFinite(c.Evaluate(10f)));
        var reversed = new FrictionCurve { ExtremumSlip = 0.5f, ExtremumValue = 1f, AsymptoteSlip = 0.1f, AsymptoteValue = 0.8f, Stiffness = 1f };
        Assert.True(float.IsFinite(reversed.Evaluate(0.3f)));
        Assert.True(float.IsFinite(reversed.Evaluate(2f)));
    }

    [Fact]
    public void SuspensionAtRestGivesExactlyTheWeight()
    {
        var s = Settings(target: 0.3f);
        var i = Input();
        i.Compression = s.TargetPosition * s.SuspensionDistance;
        float spin = 0f;
        var r = WheelModel.Step(in s, in i, ref spin);
        float weight = i.SprungMass * i.Gravity;
        Assert.Equal(weight, r.Load, precision: 3);
    }

    [Fact]
    public void LoadNeverNegative()
    {
        var s = Settings();
        s.Spring = 20000f;
        float spin = 0f;
        var i = Input();
        i.Compression = 0f; // fully extended: spring term is -Spring*Target*Dist
        i.CompressionSpeed = -100f;
        s.Damper = 1000f;
        var r = WheelModel.Step(in s, in i, ref spin);
        Assert.True(r.Load >= 0f, $"load {r.Load}");
        Assert.True(float.IsFinite(r.Load));
    }

    [Fact]
    public void AcceleratesCloseToTorqueOverEffectiveMass()
    {
        var s = Settings();
        float spin = 0f, v = 0f, u = 0f;
        var i = Input(motor: 300f);
        WheelResult r = default;
        for (int k = 0; k < 100; k++) StepSim(ref spin, ref v, ref u, s, i, out r);
        float inertia = 0.5f * s.Mass * s.Radius * s.Radius;
        float expectedA = 300f / s.Radius / (i.SprungMass + inertia / (s.Radius * s.Radius));
        float actualA = v / (100 * i.DeltaTime);
        Assert.True(MathF.Abs(actualA - expectedA) / expectedA < 0.03f,
            $"a actual {actualA}, expected {expectedA}, v {v}");
        Assert.True(r.ForwardForce > 0f);
        Assert.True(r.ForwardSlip < 0f, $"accelerating slip must be negative, got {r.ForwardSlip}");
    }

    [Fact]
    public void HugeTorqueSpinsWheelAndEndsNearAsymptoteForce()
    {
        var s = Settings();
        float spin = 0f, v = 0f, u = 0f;
        var i = Input(motor: 5000f);
        WheelResult r = default;
        for (int k = 0; k < 100; k++) StepSim(ref spin, ref v, ref u, s, i, out r);
        float load = 400f * 9.81f;
        float asymptoteForce = load * s.Forward.AsymptoteValue * s.Forward.Stiffness;
        Assert.True(MathF.Abs(r.ForwardForce - asymptoteForce) / asymptoteForce < 0.15f,
            $"Fx {r.ForwardForce}, asymptote force {asymptoteForce}");
        Assert.True(spin * s.Radius > v * 1.5f, $"wheel spinning: rim {spin * s.Radius}, v {v}");
    }

    [Fact]
    public void FullBrakeFrom20StopsAndStaysAtRestWithoutTrembling()
    {
        var s = Settings();
        float spin = 20f / s.Radius, v = 20f, u = 0f;
        var i = Input(motor: 0f, brake: 5000f);
        WheelResult r = default;
        float prevV = v;
        int signChanges = 0;
        float minV = v;
        for (int k = 0; k < 300; k++) // 6 s
        {
            StepSim(ref spin, ref v, ref u, s, i, out r);
            if (MathF.Sign(v) != MathF.Sign(prevV) && v != 0f && prevV != 0f) signChanges++;
            if (v < minV) minV = v;
            prevV = v;
        }
        Assert.True(MathF.Abs(v) < 1e-3f, $"final speed {v}");
        Assert.True(MathF.Abs(spin) < 1e-6f, $"final spin {spin}");
        Assert.True(signChanges == 0, $"sign changes {signChanges}");
        Assert.True(minV >= -1e-3f, $"overshoot below zero: {minV}");
    }

    [Fact]
    public void ParkedBrakedWheelWithSideSpeedComesToRest()
    {
        var s = Settings();
        float spin = 0f, v = 0f, u = 0.5f;
        var i = Input(brake: 5000f);
        WheelResult r = default;
        for (int k = 0; k < 150; k++) StepSim(ref spin, ref v, ref u, s, i, out r); // 3 s
        Assert.True(MathF.Abs(u) < 1e-3f, $"side speed {u}");
        Assert.True(MathF.Abs(v) < 1e-3f, $"forward speed {v}");
        Assert.True(r.SidewaysSlip != 0f || MathF.Abs(u) < 1e-6f);
    }

    [Fact]
    public void RollingWithoutTorqueLosesSpeedOnlyThroughDamping()
    {
        var s = Settings(damping: 0.5f);
        float spin = 10f / s.Radius, v = 10f, u = 0f;
        var i = Input();
        float inertia = 0.5f * s.Mass * s.Radius * s.Radius;
        float v0 = v;
        WheelResult r = default;
        for (int k = 0; k < 250; k++) StepSim(ref spin, ref v, ref u, s, i, out r); // 5 s
        // Only damping removes energy: the wheel coasts, load forces are ~0 at matched speed.
        Assert.True(v > 0f && v < v0, $"v {v} from {v0}");
        Assert.True(MathF.Abs(r.ForwardForce) < 50f, $"Fx {r.ForwardForce}");
        // Damping also slows the car through the tyre: effective inertia is
        // sprung mass + wheel inertia/R^2, so v decays at DampingRate/(I/R^2 + M).
        float eff = inertia / (s.Radius * s.Radius) + i.SprungMass;
        float expected = v0 * MathF.Exp(-s.DampingRate / eff * 5f);
        Assert.True(MathF.Abs(v - expected) < 0.05f * v0,
            $"v {v}, expected {expected}");
    }

    [Fact]
    public void CombinedSlipNeverExceedsEllipse()
    {
        var s = Settings();
        float spin = 30f / s.Radius, v = 10f, u = 3f;
        var i = Input(motor: 0f);
        WheelResult r = default;
        for (int k = 0; k < 50; k++)
        {
            StepSim(ref spin, ref v, ref u, s, i, out r);
            float maxX = r.Load * s.Forward.ExtremumValue * s.Forward.Stiffness;
            float maxY = r.Load * s.Sideways.ExtremumValue * s.Sideways.Stiffness;
            float e = MathF.Sqrt((r.ForwardForce / maxX) * (r.ForwardForce / maxX) + (r.SidewaysForce / maxY) * (r.SidewaysForce / maxY));
            Assert.True(e <= 1f + 1e-4f, $"ellipse {e} at step {k}");
        }
    }

    [Fact]
    public void SubstepCountsAgreeInNormalDriving()
    {
        var s = Settings();
        float Run(int substeps)
        {
            float spin = 0f, v = 0f, u = 0f;
            var i = Input(motor: 300f, substeps: substeps);
            WheelResult r = default;
            for (int k = 0; k < 100; k++) StepSim(ref spin, ref v, ref u, s, i, out r);
            return v;
        }
        float v1 = Run(1), v5 = Run(5), v12 = Run(12);
        Assert.True(MathF.Abs(v1 - v5) < 0.15f * MathF.Abs(v5), $"v1 {v1} vs v5 {v5}");
        Assert.True(MathF.Abs(v12 - v5) < 0.15f * MathF.Abs(v5), $"v12 {v12} vs v5 {v5}");
    }

    [Fact]
    public void NoContactSpinsOnWithMotorAndBrakeAndDamping()
    {
        var s = Settings(damping: 0.5f);
        var i = Input(motor: 100f);
        i.Contact = false;
        float spin = 10f;
        var r = WheelModel.Step(in s, in i, ref spin);
        Assert.Equal(0f, r.Load);
        Assert.Equal(0f, r.ForwardForce);
        Assert.Equal(0f, r.SidewaysForce);
        Assert.True(spin > 10f, $"spin {spin}");
    }

    [Fact]
    public void ZeroSprungMassGivesNoForceAndZeroDeltaTimeLeavesSpin()
    {
        var s = Settings();
        float spin = 5f;
        var i0 = Input();
        i0.SprungMass = 0f;
        var r0 = WheelModel.Step(in s, in i0, ref spin);
        Assert.Equal(0f, r0.ForwardForce);
        Assert.Equal(0f, r0.SidewaysForce);
        Assert.True(float.IsFinite(r0.Load));

        spin = 5f;
        var iz = Input(motor: 1000f, brake: 1000f, dt: 0f);
        var rz = WheelModel.Step(in s, in iz, ref spin);
        Assert.Equal(5f, spin);
        Assert.Equal(0f, rz.ForwardForce);
        Assert.Equal(0f, rz.SidewaysForce);
    }

    [Fact]
    public void DegenerateRadiusAndMassStayFinite()
    {
        var s = Settings();
        s.Radius = 0f;
        s.Mass = 0f;
        var i = Input(motor: 100f);
        float spin = 0f;
        var r = WheelModel.Step(in s, in i, ref spin);
        Assert.True(float.IsFinite(spin));
        Assert.True(float.IsFinite(r.ForwardForce));
        Assert.True(float.IsFinite(r.Load));
    }

    [Fact]
    public void NoNaNOverRandomInputs()
    {
        var s = Settings();
        float spin = 0f;
        var rng = new Random(12345);
        for (int k = 0; k < 10_000; k++)
        {
            var i = new WheelInput
            {
                Contact = rng.Next(2) == 0,
                Compression = (float)(rng.NextDouble() * 2 - 0.5),
                CompressionSpeed = (float)(rng.NextDouble() * 20 - 10),
                SprungMass = (float)(rng.NextDouble() * 2000),
                Gravity = 9.81f,
                ForwardSpeed = (float)(rng.NextDouble() * 80 - 40),
                SidewaysSpeed = (float)(rng.NextDouble() * 40 - 20),
                MotorTorque = (float)(rng.NextDouble() * 20000 - 10000),
                BrakeTorque = (float)(rng.NextDouble() * 10000),
                DeltaTime = (float)(rng.NextDouble() * 0.05),
                Substeps = rng.Next(0, 40),
            };
            spin = (float)(rng.NextDouble() * 200 - 100);
            var ss = s;
            if (k % 7 == 0) ss.Radius = (float)rng.NextDouble() * 0.5f;
            if (k % 11 == 0) ss.Mass = (float)rng.NextDouble() * 50f;
            if (k % 13 == 0) ss.DampingRate = (float)rng.NextDouble() * 2f;
            var r = WheelModel.Step(in ss, in i, ref spin);
            Assert.True(float.IsFinite(spin), $"spin at {k}");
            Assert.True(float.IsFinite(r.Load), $"load at {k}");
            Assert.True(float.IsFinite(r.ForwardForce), $"Fx at {k}");
            Assert.True(float.IsFinite(r.SidewaysForce), $"Fy at {k}");
            Assert.True(float.IsFinite(r.ForwardSlip), $"slipF at {k}");
            Assert.True(float.IsFinite(r.SidewaysSlip), $"slipS at {k}");
        }
    }

    [Fact]
    public void StepAllocatesNothingWhenWarmedUp()
    {
        var s = Settings();
        var i = Input(motor: 300f, u: 1f);
        float spin = 3f;
        long least = Allocations.Steady(() =>
        {
            for (int k = 0; k < 500; k++)
            {
                var ii = i;
                float sp = spin;
                var r = WheelModel.Step(in s, in ii, ref sp);
                _ = r.ForwardForce;
                _ = sp;
            }
        });
        Assert.Equal(0, least);
    }
}
