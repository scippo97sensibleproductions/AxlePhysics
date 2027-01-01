using System;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class PoseWriteTests : World
{
    static readonly int[][] Orders =
    {
        new[] { 0, 1, 2 }, new[] { 0, 2, 1 }, new[] { 1, 0, 2 },
        new[] { 1, 2, 0 }, new[] { 2, 0, 1 }, new[] { 2, 1, 0 },
    };

    static void SameRotation(Quaternion expected, Quaternion actual, string what) =>
        Assert.True(MathF.Abs(Quaternion.Dot(expected, actual)) > 0.9999f, $"{what}: expected {expected}, got {actual}");

    [Fact]
    public void ThreeNestedBodiesEndAtTheirOwnPosesInEveryRegistrationOrder()
    {
        for (int trial = 0; trial < Orders.Length; trial++)
        {
            int[] order = Orders[trial];
            float x = trial * 40f;
            var rootGo = new GameObject("Root" + trial);
            rootGo.transform.position = new Vector3(x, 0f, 0f);
            var midGo = new GameObject("Mid" + trial);
            midGo.transform.SetParent(rootGo.transform, false);
            midGo.transform.position = new Vector3(x + 3f, 0f, 0f);
            var leafGo = new GameObject("Leaf" + trial);
            leafGo.transform.SetParent(midGo.transform, false);
            leafGo.transform.position = new Vector3(x + 6f, 0f, 0f);

            var gos = new[] { rootGo, midGo, leafGo };
            foreach (int i in order)
            {
                BoxCollider box = gos[i].AddComponent<BoxCollider>();
                box.size = Vector3.one * 0.2f;
            }
            var bodies = new Rigidbody[3];
            foreach (int i in order) bodies[i] = gos[i].AddComponent<Rigidbody>();
            foreach (int i in order) bodies[i].Host.Flush();

            for (int i = 0; i < 3; i++)
            {
                bodies[i].useGravity = false;
                bodies[i].linearVelocity = new Vector3(1f + i, 0f, 0f);
                bodies[i].angularVelocity = new Vector3(0f, 0f, 1.5f * (i + 1));
            }

            Steps(10);
            for (int i = 0; i < 3; i++)
            {
                Rigidbody body = bodies[i];
                Near(body.position, body.transform.position, 0.002f);
                SameRotation(body.rotation, body.transform.rotation, $"trial {trial} body {i}");
            }
        }
    }

    [Fact]
    public void BodyMovedUnderAnotherAtRunTimeIsWrittenAfterItsNewParent()
    {
        Rigidbody child = DynamicBox("Child", new Vector3(4f, 0f, 0f));
        child.useGravity = false;
        Rigidbody parent = DynamicBox("Parent", new Vector3(0f, 0f, 0f));
        parent.useGravity = false;
        Steps(1);

        child.transform.SetParent(parent.transform, true); // keeps the world pose, so Pull sees no change
        parent.linearVelocity = new Vector3(1f, 0f, 0f);
        child.linearVelocity = new Vector3(0f, 1f, 0f);
        Steps(1);

        Assert.Equal(1, child.Host.Depth);
        Near(parent.position, parent.transform.position, 0.001f);
        Near(child.position, child.transform.position, 0.001f);
        SameRotation(child.rotation, child.transform.rotation, "reparented child");
    }

    [Fact]
    public void AThousandFlatBodiesUseOneWritePass()
    {
        for (int i = 0; i < 1000; i++)
        {
            Rigidbody body = DynamicBox("Flat" + i, new Vector3(i * 3f, 100f, 0f));
            body.useGravity = false;
            body.linearVelocity = new Vector3(1f, 0f, 0f);
        }
        Steps(1);

        PoseSync.s_writePasses = 0;
        PoseSync.Push();
        Assert.Equal(1, PoseSync.s_writePasses);
    }

    [Fact]
    public void ManyBodiesWrittenByAJobFollowTheirBodiesAndANewParentIsSeenAtOnce()
    {
        var bodies = new Rigidbody[700];
        for (int i = 0; i < bodies.Length; i++)
        {
            bodies[i] = DynamicBox("Many" + i, new Vector3(5f + i * 3f, 100f, 2f));
            bodies[i].angularVelocity = new Vector3(0f, 1f, 0f);
        }
        Steps(3);
        for (int i = 0; i < bodies.Length; i++) Near(bodies[i].position, bodies[i].transform.position, 0.001f);
        Assert.True(bodies[699].transform.position.y < 100f);

        Rigidbody child = bodies[650], parent = bodies[600];
        child.transform.SetParent(parent.transform, true);
        Steps(1);
        Assert.Equal(1, child.Host.Depth);
        Near(child.position, child.transform.position, 0.001f);
        SameRotation(child.rotation, child.transform.rotation, "child");

        child.transform.SetParent(null, true);
        Steps(1);
        Assert.Equal(0, child.Host.Depth);
        Near(child.position, child.transform.position, 0.001f);
    }

    [Fact]
    public void ScaleChangeOfOnePointFiveTimesTenToTheMinusFourMarksNothing()
    {
        Rigidbody body = DynamicBox("Scaled", new Vector3(0f, 0f, 0f));
        body.useGravity = false;
        Steps(1);
        BodyHost host = body.Host;
        Assert.False(host.Queued);

        body.transform.localScale = Vector3.one * 1.00015f;
        PoseSync.Pull();
        Assert.False(host.Queued);

        body.transform.localScale = Vector3.one * 1.001f;
        PoseSync.Pull();
        Assert.True(host.Queued);
    }
}
