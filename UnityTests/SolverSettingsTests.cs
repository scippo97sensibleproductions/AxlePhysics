using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Solver iteration counts and sleepThreshold reach the Jolt body.</summary>
public sealed class SolverSettingsTests : World
{
    static float Penetration(int iterations)
    {
        Floor();
        Rigidbody light = DynamicBox("Light", new Vector3(0f, 0.5f, 0f), 1f);
        light.mass = 1f;
        light.solverIterations = iterations;
        light.sleepThreshold = 0f;
        Rigidbody heavy = DynamicBox("Heavy", new Vector3(0f, 1.5f, 0f), 1f);
        heavy.mass = 200f;
        heavy.solverIterations = iterations;
        heavy.sleepThreshold = 0f;
        Steps(120);
        float lightTop = light.transform.position.y + 0.5f;
        float heavyBottom = heavy.transform.position.y - 0.5f;
        return lightTop - heavyBottom;
    }

    [Fact]
    public void MoreSolverIterationsPenetrateLessUnderA200TimesHeavierLoad()
    {
        float atDefault = Penetration(6);
        GameObject.DestroyAll();
        PhysicsRuntime.Shutdown();
        float boosted = Penetration(60);
        Assert.True(atDefault > 0.001f, $"penetration at solverIterations 6 = {atDefault}");
        Assert.True(boosted < atDefault,
            $"penetration at solverIterations 60 ({boosted}) should be below solverIterations 6 ({atDefault})");
    }

    [Fact]
    public void ValuesSetBeforeTheBodyExistsAreApplied()
    {
        Floor();
        Rigidbody body = DynamicBox("Tuned", new Vector3(0f, 0.5f, 0f));
        body.solverIterations = 60;
        body.solverVelocityIterations = 5;
        body.sleepThreshold = 0f;
        Steps(300);
        Assert.False(body.IsSleeping());
    }

    [Fact]
    public void SleepThresholdZeroKeepsARestingBodyAwakeThenPositiveLetsItSleep()
    {
        Floor();
        Rigidbody body = DynamicBox("Sleeper", new Vector3(0f, 0.5f, 0f));
        body.sleepThreshold = 0f;
        Steps(250);
        Assert.False(body.IsSleeping());
        body.sleepThreshold = 0.005f;
        Steps(250);
        Assert.True(body.IsSleeping());
        body.sleepThreshold = 0f;
        Assert.False(body.IsSleeping());
        Steps(250);
        Assert.False(body.IsSleeping());
    }
}
