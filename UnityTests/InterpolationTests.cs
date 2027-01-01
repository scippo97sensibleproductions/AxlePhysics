using System;
using System.Collections.Generic;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Interpolation facts: 10 m/s along x, gravity off, 0.2 m per 0.02 s step, 0.05 m per 0.005 s frame.</summary>
public sealed class InterpolationTests : World
{
    sealed class FixedProbe : MonoBehaviour
    {
        public Rigidbody Body;
        public readonly List<Vector3> TransformAtFixed = new();
        public readonly List<Vector3> BodyAtFixed = new();
        void FixedUpdate()
        {
            TransformAtFixed.Add(Body.transform.position);
            BodyAtFixed.Add(Body.position);
        }
    }

    sealed class WriteBack : MonoBehaviour
    {
        public Rigidbody Body;
        void Update() => Body.transform.position = Body.transform.position;
    }

    sealed class KinematicMover : MonoBehaviour
    {
        public Rigidbody Body;
        Vector3 _target;
        void FixedUpdate()
        {
            _target.x += 0.2f;
            Body.MovePosition(_target);
        }
    }

    /// <summary>Runs code right after every step, where a WaitForFixedUpdate coroutine resumes.</summary>
    static void AfterEveryStep(Action action)
    {
        var loop = UnityEngine.LowLevel.PlayerLoop.GetCurrentPlayerLoop();
        int phase = Array.FindIndex(loop.subSystemList, s => s.type == typeof(UnityEngine.PlayerLoop.FixedUpdate));
        var systems = new List<UnityEngine.LowLevel.PlayerLoopSystem>(loop.subSystemList[phase].subSystemList)
        {
            new() { type = typeof(InterpolationTests), updateDelegate = () => action() },
        };
        loop.subSystemList[phase].subSystemList = systems.ToArray();
        UnityEngine.LowLevel.PlayerLoop.SetPlayerLoop(loop);
    }

    sealed class FixedCounter : MonoBehaviour
    {
        public int Count;
        void FixedUpdate() => Count++;
    }

    static Rigidbody MovingBody(string name, RigidbodyInterpolation mode, Vector3 velocity)
    {
        Rigidbody body = DynamicBox(name, Vector3.zero);
        body.useGravity = false;
        body.interpolation = mode;
        body.linearVelocity = velocity;
        return body;
    }

    static void Frames(int count)
    {
        for (int i = 0; i < count; i++) FakeEngine.Frame(0.005f);
    }

    static void EqualX(float expected, float actual, float tolerance, string what) =>
        Assert.True(MathF.Abs(expected - actual) <= tolerance, $"{what}: expected {expected}, got {actual}");

    static void InRangeX(float low, float high, float actual, string what) =>
        Assert.True(actual >= low && actual <= high, $"{what}: expected in [{low}, {high}], got {actual}");

    [Fact]
    public void InterpolationNoneChangesOnlyOnStepFrames()
    {
        Rigidbody body = MovingBody("None", RigidbodyInterpolation.None, new Vector3(10, 0, 0));
        float previousTransformX = body.transform.position.x;
        float previousBodyX = body.position.x;
        int steps = 0;
        for (int frame = 0; frame < 12; frame++)
        {
            Frames(1);
            float transformX = body.transform.position.x;
            float bodyX = body.position.x;
            EqualX(bodyX, transformX, 0.001f, $"frame {frame} transform vs body");
            if (MathF.Abs(bodyX - previousBodyX) > 0.001f) steps++;
            else EqualX(previousTransformX, transformX, 0.001f, $"frame {frame} non-step transform");
            previousTransformX = transformX;
            previousBodyX = bodyX;
        }
        Assert.Equal(3, steps);
        EqualX(0.6f, body.position.x, 0.01f, "body x after 12 frames");
    }

    [Fact]
    public void InterpolationInterpolateGrowsEvenlyAndLagsOneStep()
    {
        Rigidbody body = MovingBody("Interpolate", RigidbodyInterpolation.Interpolate, new Vector3(10, 0, 0));
        Frames(8);
        float previousX = body.transform.position.x;
        for (int frame = 0; frame < 8; frame++)
        {
            Frames(1);
            float x = body.transform.position.x;
            EqualX(0.05f, x - previousX, 0.001f, $"frame {frame} growth");
            float lag = body.position.x - x;
            Assert.True(lag >= 0.04f && lag <= 0.2001f, $"frame {frame} lag: expected in [0.04, 0.2001], got {lag} (body {body.position.x}, transform {x})");
            previousX = x;
        }
    }

    [Fact]
    public void InterpolationExtrapolateGrowsEvenlyAndIsAhead()
    {
        Rigidbody body = MovingBody("Extrapolate", RigidbodyInterpolation.Extrapolate, new Vector3(10, 0, 0));
        Frames(8);
        float previousX = body.transform.position.x;
        bool aheadSeen = false;
        for (int frame = 0; frame < 8; frame++)
        {
            Frames(1);
            float x = body.transform.position.x;
            EqualX(0.05f, x - previousX, 0.001f, $"frame {frame} growth");
            float ahead = x - body.position.x;
            Assert.True(ahead >= -0.001f && ahead <= 0.2001f, $"frame {frame} ahead: expected in [-0.001, 0.2001], got {ahead} (body {body.position.x}, transform {x})");
            if (ahead > 0.04f) aheadSeen = true;
            previousX = x;
        }
        Assert.True(aheadSeen, "extrapolated transform never got ahead of rigidbody.position");
    }

    [Fact]
    public void BodyPositionIsTrueAndMatchesTransformInFixedUpdate()
    {
        Rigidbody body = MovingBody("True", RigidbodyInterpolation.Interpolate, new Vector3(10, 0, 0));
        var probe = body.gameObject.AddComponent<FixedProbe>();
        probe.Body = body;
        Steps(6);
        EqualX(1.2f, body.position.x, 0.01f, "body x after 6 steps");
        Assert.Equal(6, probe.BodyAtFixed.Count);
        for (int i = 0; i < probe.BodyAtFixed.Count; i++)
        {
            EqualX(i * 0.2f, probe.BodyAtFixed[i].x, 0.01f, $"FixedUpdate {i} body x");
            Near(probe.BodyAtFixed[i], probe.TransformAtFixed[i], 0.001f);
        }
    }

    [Fact]
    public void WritingTransformBackInUpdateDoesNotMoveBody()
    {
        Rigidbody body = MovingBody("WriteBack", RigidbodyInterpolation.Interpolate, new Vector3(10, 0, 0));
        var writer = body.gameObject.AddComponent<WriteBack>();
        writer.Body = body;
        Frames(24);
        float x = body.transform.position.x;
        Assert.True(!float.IsNaN(x) && !float.IsInfinity(x), $"transform x not finite: {x}");
        EqualX(1.2f, body.position.x, 0.02f, "body x after 24 frames (6 steps)");
        Assert.True(MathF.Abs(body.position.x - x) <= 0.2001f, $"transform/body gap: expected <= 0.2001, got {MathF.Abs(body.position.x - x)} (body {body.position.x}, transform {x})");
    }

    [Fact]
    public void TransformTeleportHasNoSmear()
    {
        Rigidbody body = MovingBody("TransformTeleport", RigidbodyInterpolation.Interpolate, new Vector3(10, 0, 0));
        Frames(8);
        float beforeX = body.transform.position.x;
        body.transform.position = new Vector3(5, 0, 0);
        for (int frame = 0; frame < 5; frame++)
        {
            Frames(1);
            InRangeX(4.999f, 5.2001f, body.transform.position.x, $"frame {frame} after transform teleport from {beforeX}");
        }
    }

    [Fact]
    public void RigidbodyPositionTeleportHasNoSmearAfterNextStep()
    {
        Rigidbody body = MovingBody("BodyTeleport", RigidbodyInterpolation.Interpolate, new Vector3(10, 0, 0));
        Frames(8);
        float beforeX = body.transform.position.x;
        body.position = new Vector3(5, 0, 0);
        Frames(4); // through the next step
        for (int frame = 0; frame < 3; frame++)
        {
            InRangeX(4.999f, 5.2001f, body.transform.position.x, $"frame {frame} after step following rigidbody teleport from {beforeX}");
            Frames(1);
        }
    }

    [Fact]
    public void InterpolatedRotationGrowsEvenlyAndStaysNormalised()
    {
        Rigidbody body = MovingBody("Spin", RigidbodyInterpolation.Interpolate, Vector3.zero);
        body.angularVelocity = new Vector3(0, 3, 0);
        Frames(8);
        float previousAngle = 2f * MathF.Atan2(body.transform.rotation.y, body.transform.rotation.w);
        for (int frame = 0; frame < 8; frame++)
        {
            Frames(1);
            Quaternion q = body.transform.rotation;
            float length = MathF.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            EqualX(1f, length, 0.001f, $"frame {frame} quaternion length");
            float angle = 2f * MathF.Atan2(q.y, q.w);
            EqualX(0.015f, angle - previousAngle, 0.001f, $"frame {frame} angle growth");
            previousAngle = angle;
        }
    }

    [Fact]
    public void SwitchingInterpolationOffAndOnNeverGoesBackwardsFar()
    {
        Rigidbody body = MovingBody("Switch", RigidbodyInterpolation.Interpolate, new Vector3(10, 0, 0));
        Frames(8);
        float previousX = body.transform.position.x;
        body.interpolation = RigidbodyInterpolation.None;
        for (int frame = 0; frame < 4; frame++)
        {
            Frames(1);
            float x = body.transform.position.x;
            Assert.True(x >= previousX - 0.2001f, $"switch off frame {frame}: expected >= {previousX - 0.2001f}, got {x}");
            previousX = x;
        }
        EqualX(body.position.x, body.transform.position.x, 0.001f, "transform vs body after switching off and stepping");
        float atSwitchOnX = body.transform.position.x;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        for (int frame = 0; frame < 8; frame++)
        {
            Frames(1);
            float x = body.transform.position.x;
            Assert.True(x >= previousX - 0.2001f, $"switch on frame {frame}: expected >= {previousX - 0.2001f}, got {x}");
            Assert.True(x >= atSwitchOnX - 0.2001f, $"switch on frame {frame}: expected >= {atSwitchOnX - 0.2001f}, got {x}");
            previousX = x;
        }
        Assert.True(body.position.x - body.transform.position.x <= 0.2001f, $"lag after switching on: expected <= 0.2001, got {body.position.x - body.transform.position.x}");
    }

    [Fact]
    public void KinematicMovePositionInterpolatesEvenly()
    {
        Rigidbody body = MovingBody("Kinematic", RigidbodyInterpolation.Interpolate, Vector3.zero);
        body.isKinematic = true;
        var mover = body.gameObject.AddComponent<KinematicMover>();
        mover.Body = body;
        Frames(8);
        EqualX(0.4f, body.position.x, 0.01f, "kinematic body x after 2 steps");
        float previousX = body.transform.position.x;
        for (int frame = 0; frame < 8; frame++)
        {
            Frames(1);
            float x = body.transform.position.x;
            EqualX(0.05f, x - previousX, 0.001f, $"frame {frame} kinematic growth");
            previousX = x;
        }
    }

    [Fact]
    public void BodyPlacedByHandAfterEveryStepMovesEvenly()
    {
        Rigidbody body = MovingBody("Character", RigidbodyInterpolation.Interpolate, Vector3.zero);
        body.isKinematic = true;
        // Body and Transform are both written, as character controllers do.
        Vector3 target = Vector3.zero;
        AfterEveryStep(() =>
        {
            target.x += 0.2f;
            body.position = target;
            body.transform.position = target;
        });
        Frames(12);
        float previousX = body.transform.position.x;
        for (int frame = 0; frame < 12; frame++)
        {
            Frames(1);
            float x = body.transform.position.x;
            EqualX(0.05f, x - previousX, 0.001f, $"frame {frame} growth");
            Assert.True(body.position.x - x is >= -0.001f and <= 0.201f, $"frame {frame}: body {body.position.x}, transform {x}");
            previousX = x;
        }
    }

    [Fact]
    public void ManyBodiesSurviveMixedDestruction()
    {
        var bodies = new List<(GameObject Go, Rigidbody Body)>();
        for (int batch = 0; batch < 7; batch++)
        {
            for (int k = 0; k < 100; k++)
            {
                int i = batch * 100 + k;
                var position = new Vector3((i % 35) * 3f, (i / 35) * 3f, 0);
                Rigidbody body = DynamicBox($"Body{i}", position);
                body.useGravity = false;
                body.interpolation = RigidbodyInterpolation.None;
                body.linearVelocity = new Vector3(2, 0, 0);
                bodies.Add((body.gameObject, body));
            }
            Steps(1);
        }
        Assert.Equal(700, bodies.Count);
        var gone = new bool[bodies.Count];
        for (int i = bodies.Count - 1; i >= 0; i -= 3)
        {
            gone[i] = true;
            Object.Destroy(bodies[i].Go);
        }
        Steps(2);
        for (int i = 0; i < bodies.Count; i += 5)
        {
            if (gone[i]) continue;
            gone[i] = true;
            Object.Destroy(bodies[i].Go);
        }
        Steps(2);
        Steps(1);
        int survivors = 0;
        for (int i = 0; i < bodies.Count; i++)
        {
            if (gone[i]) continue;
            survivors++;
            Vector3 expected = bodies[i].Body.position;
            Vector3 actual = bodies[i].Go.transform.position;
            Assert.True((expected - actual).magnitude <= 0.001f, $"Body{i}: expected ({expected.x}, {expected.y}, {expected.z}), got ({actual.x}, {actual.y}, {actual.z})");
        }
        Assert.True(survivors > 300 && survivors < 700, $"survivor count: expected between 301 and 699, got {survivors}");
    }

    [Fact]
    public void LongFrameRunsFiveStepsAndZeroFrameRunsNone()
    {
        Rigidbody body = MovingBody("LongFrame", RigidbodyInterpolation.None, new Vector3(10, 0, 0));
        var counter = body.gameObject.AddComponent<FixedCounter>();
        FakeEngine.Frame(0f);
        Assert.Equal(0, counter.Count);
        EqualX(0f, body.position.x, 0.001f, "body x after zero frame");
        FakeEngine.Frame(0.1f);
        Assert.Equal(5, counter.Count);
        EqualX(1f, body.position.x, 0.01f, "body x after 0.1 s frame");
        EqualX(body.position.x, body.transform.position.x, 0.001f, "transform vs body after long frame");
    }
}
