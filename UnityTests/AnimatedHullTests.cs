using System;
using System.Collections.Generic;
using System.Diagnostics;
using AxlePhysics.Unity;
using UnityEngine;
using Xunit;
using Xunit.Abstractions;
using Mesh = UnityEngine.Mesh;
using MeshCollider = AxlePhysics.Unity.MeshCollider;
using Rigidbody = AxlePhysics.Unity.Rigidbody;
namespace AxlePhysics.Unity.Tests;

/// <summary>A character that collides through hulls on its bones: every bone moves every step.</summary>
public sealed class AnimatedHullTests(ITestOutputHelper output) : World
{
    const int Bones = 19;

    static Mesh Ball(int seed)
    {
        var random = new System.Random(seed); var vertices = new Vector3[120]; var triangles = new int[vertices.Length * 3];
        for (int i = 0; i < vertices.Length; i++)
        {
            float y = 2f * (i + 0.5f) / vertices.Length - 1f, r = MathF.Sqrt(1f - y * y), a = i * 2.39996f, size = 0.08f + 0.02f * (float)random.NextDouble();
            vertices[i] = new Vector3(MathF.Cos(a) * r, y, MathF.Sin(a) * r) * size;
            triangles[i * 3] = i; triangles[i * 3 + 1] = (i + 1) % vertices.Length; triangles[i * 3 + 2] = (i + 2) % vertices.Length;
        }
        return new Mesh { vertices = vertices, triangles = triangles };
    }

    static List<Transform> Character(out Rigidbody body)
    {
        var root = new GameObject("Character"); root.transform.position = new Vector3(0f, 1f, 0f);
        body = root.AddComponent<Rigidbody>(); body.isKinematic = true;
        var bones = new List<Transform>();
        for (int i = 0; i < Bones; i++)
        {
            var bone = new GameObject("Bone" + i); bone.transform.SetParent(root.transform, false);
            bone.transform.localPosition = new Vector3(i % 3 * 0.2f, i * 0.09f, 0f);
            MeshCollider hull = bone.AddComponent<MeshCollider>(); hull.sharedMesh = Ball(i); hull.convex = true;
            bones.Add(bone.transform);
        }
        return bones;
    }

    double Run(List<Transform> bones, float scaleNoise, int steps)
    {
        var times = new double[steps];
        for (int s = 0; s < steps; s++)
        {
            for (int i = 0; i < bones.Count; i++)
            {
                bones[i].localPosition = new Vector3(i % 3 * 0.2f + 0.02f * MathF.Sin(s * 0.3f + i), i * 0.09f, 0f);
                bones[i].localScale = Vector3.one * (1f + scaleNoise * MathF.Sin(s * 1.7f + i));
            }
            long start = Stopwatch.GetTimestamp(); PhysicsRuntime.Step(0.02f); times[s] = Stopwatch.GetElapsedTime(start).TotalMilliseconds;
        }
        Array.Sort(times); return times[steps / 2];
    }

    [Fact]
    public void AnimatedCharacterIsCheapEvenWithScaleNoise()
    {
        List<Transform> bones = Character(out _); Steps(3);
        Run(bones, 0f, 30);
        double still = Run(bones, 0f, 100), noisy = Run(bones, 5e-5f, 100);
        long before = GC.GetAllocatedBytesForCurrentThread(); Run(bones, 0f, 50); long bytes = (GC.GetAllocatedBytesForCurrentThread() - before) / 50;
        output.WriteLine($"MEASURED step ms: exact scale {still:F3}, noisy scale {noisy:F3}; {bytes} bytes per step");
        Assert.True(noisy < still * 2 + 0.3, $"scale noise costs {noisy:F3} ms against {still:F3} ms: hulls are cooked again");
    }

    [Fact]
    public void InertiaIsFreshWhenTheBodyTurnsDynamic()
    {
        List<Transform> bones = Character(out Rigidbody body); Steps(3);
        Vector3 before = body.centerOfMass;
        foreach (Transform bone in bones) bone.localPosition += new Vector3(2f, 0f, 0f);
        Steps(2); body.isKinematic = false; Steps(1);
        Assert.InRange(body.centerOfMass.x - before.x, 1.99f, 2.01f);
    }

    [Fact]
    public void HullsFollowTheirBones()
    {
        List<Transform> bones = Character(out _); Steps(3);
        bones[4].localPosition = new Vector3(5f, 0f, 0f); Steps(1);
        Assert.True(AxlePhysics.Unity.Physics.Raycast(new Vector3(5f, 5f, 0f), Vector3.down, out AxlePhysics.Unity.RaycastHit hit, 10f));
        Assert.Same(bones[4].GetComponent<MeshCollider>(), hit.collider);
    }
}
