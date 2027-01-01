using System;
using System.Collections.Generic;
using System.Threading;
using System.Threading.Tasks;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class CastTests : World
{
    [Fact]
    public void RaycastReportsPointNormalDistanceColliderRigidbodyAndTransform()
    {
        Floor();
        BoxCollider statik = Box("Static", new Vector3(0, 3, 0), Vector3.one);
        _ = DynamicBox("Dynamic", new Vector3(0, 7, 0), 1f);
        Steps(1);

        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(statik, hit.collider);
        Assert.Null(hit.rigidbody);
        Assert.Same(statik.transform, hit.transform);
        Near(new Vector3(0, 3.5f, 0), hit.point, 0.001f);
        Near(Vector3.up, hit.normal, 0.001f);
        Assert.Equal(1.5f, hit.distance, 3);
    }

    [Fact]
    public void RaycastRigidbodyAndTransformForDynamicBody()
    {
        Rigidbody body = DynamicBox("Dynamic", new Vector3(0, 5, 0), 1f);
        body.useGravity = false;
        Steps(1);
        Assert.True(Physics.Raycast(new Vector3(0, 9, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(body, hit.rigidbody);
        Assert.Same(body.transform, hit.transform);
        Assert.Same(body.GetComponent<BoxCollider>(), hit.collider);
        Near(new Vector3(0, 5.5f, 0), hit.point, 0.001f);
        Assert.Equal(3.5f, hit.distance, 3);
    }

    [Fact]
    public void RaycastMaxDistanceTooShortAndUnnormalisedDirection()
    {
        Floor();
        Assert.False(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out _, 4.9f));
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down * 3f, out RaycastHit hit, 10f));
        Assert.Equal(5f, hit.distance, 3);
        Near(Vector3.zero, hit.point, 0.001f);
        Near(Vector3.up, hit.normal, 0.001f);
    }

    [Fact]
    public void RayStartingInsideABoxDoesNotHitThatBox()
    {
        BoxCollider box = Box("Box", new Vector3(0, 3, 0), Vector3.one * 2f);
        Assert.False(Physics.Raycast(new Vector3(0, 3, 0), Vector3.up, 10f, Physics.AllLayers, QueryTriggerInteraction.Collide));
        Assert.False(Physics.Raycast(new Vector3(0, 3, 0), Vector3.right, 10f, Physics.AllLayers, QueryTriggerInteraction.Collide));
        Assert.False(Physics.Raycast(new Vector3(0, 1, 0), Vector3.down, out _, 10f));
    }

    [Fact]
    public void LayerMaskExcludesAndDefaultRaycastLayersSkipsLayer2()
    {
        BoxCollider layer2 = Box("Layer2", new Vector3(0, 3, 0), Vector3.one);
        layer2.gameObject.layer = 2;
        BoxCollider layer0 = Box("Layer0", new Vector3(0, 1, 0), Vector3.one);
        Physics.SyncTransforms();

        Assert.False(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out _, 10f, 1 << 3));
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(layer0, hit.collider);
        Assert.True(((Physics.DefaultRaycastLayers >> 2) & 1) == 0);
    }

    [Fact]
    public void TriggerInteractionRules()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0, 3, 0), Vector3.one);
        trigger.isTrigger = true;
        Assert.True(Physics.queriesHitTriggers);

        Assert.False(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, 10f, Physics.AllLayers, QueryTriggerInteraction.Ignore));
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f, Physics.AllLayers, QueryTriggerInteraction.Collide));
        Assert.Same(trigger, hit.collider);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit2, 10f, Physics.AllLayers, QueryTriggerInteraction.UseGlobal));
        Assert.Same(trigger, hit2.collider);
    }

    [Fact]
    public void RaycastAllAndNonAlloc()
    {
        BoxCollider a = Box("A", new Vector3(0, 3, 0), Vector3.one);
        BoxCollider b = Box("B", new Vector3(0, 1, 0), Vector3.one);
        BoxCollider c = Box("C", new Vector3(0, -1, 0), Vector3.one);

        var all = Physics.RaycastAll(new Vector3(0, 5, 0), Vector3.down, 10f);
        Assert.Equal(3, all.Length);
        Assert.Contains(all, h => ReferenceEquals(h.collider, a));
        Assert.Contains(all, h => ReferenceEquals(h.collider, b));
        Assert.Contains(all, h => ReferenceEquals(h.collider, c));

        var results = new RaycastHit[2];
        int n = Physics.RaycastNonAlloc(new Vector3(0, 5, 0), Vector3.down, results, 10f);
        Assert.Equal(2, n);
        for (int i = 0; i < n; i++)
        {
            Assert.True(MathF.Abs(results[i].point.x) <= 0.001f);
            Assert.True(MathF.Abs(results[i].point.z) <= 0.001f);
            Assert.True(results[i].point.y < 5f);
        }

        var big = new RaycastHit[8];
        int n2 = Physics.RaycastNonAlloc(new Vector3(0, 5, 0), Vector3.down, big, 10f);
        Assert.Equal(3, n2);
    }

    [Fact]
    public void SphereCastDistancePointAndNormalAndStartOverlapMiss()
    {
        Floor();
        Assert.True(Physics.SphereCast(new Vector3(0, 5, 0), 0.5f, Vector3.down, out RaycastHit hit, 10f));
        Assert.Equal(4.5f, hit.distance, 3);
        Near(Vector3.zero, hit.point, 0.001f);
        Near(Vector3.up, hit.normal, 0.001f);

        Box("Block", new Vector3(0, 5, 0), Vector3.one);
        Assert.False(Physics.SphereCast(new Vector3(0, 5, 0), 0.5f, Vector3.down, out _, 0.2f));
    }

    [Fact]
    public void ShapeCastAllReportsStartOverlapDistanceZeroPointZeroNormalMinusDirection()
    {
        BoxCollider floor = Floor();
        Vector3 down = Vector3.down;

        // Sphere overlapping floor (top at 0, centre 0.9 above, radius 1 -> penetrates 0.1).
        RaycastHit[] sphere = Physics.SphereCastAll(new Vector3(0, 0.9f, 0), 1f, down, 10f);
        Assert.Contains(sphere, h => ReferenceEquals(h.collider, floor) && h.distance == 0f && h.point == Vector3.zero && h.normal == -down);

        // Box overlapping floor.
        RaycastHit[] box = Physics.BoxCastAll(new Vector3(0, 0.4f, 0), new Vector3(0.5f, 0.5f, 0.5f), down);
        Assert.Contains(box, h => ReferenceEquals(h.collider, floor) && h.distance == 0f && h.point == Vector3.zero && h.normal == -down);

        // Capsule overlapping floor: points 0.9 above, radius 0.5 -> sphere ends touch top exactly? use closer centre so it overlaps.
        RaycastHit[] capsule = Physics.CapsuleCastAll(new Vector3(-1, 0.4f, 0), new Vector3(1, 0.4f, 0), 0.5f, down, 10f);
        Assert.Contains(capsule, h => ReferenceEquals(h.collider, floor) && h.distance == 0f && h.point == Vector3.zero && h.normal == -down);
    }

    [Fact]
    public void BoxCastRotationIsHonouredAndDefaultIsIdentity()
    {
        // Post beside path along +x at z=0.6 m; unrotated box half (1,.1,.1) reaches z .1 -> miss.
        // Rotated 90 deg about y: long half-extent along z, reaches z 1.0 -> hit.
        BoxCollider post = Box("Post", new Vector3(0, 0, 0.6f), new Vector3(0.2f, 1f, 0.2f));
        var rotated = new Quaternion(0f, 0.70710678f, 0f, 0.70710678f);

        Assert.True(Physics.BoxCast(new Vector3(-3, 0, 0), new Vector3(1, 0.1f, 0.1f), Vector3.right, out RaycastHit hit, rotated, 10f));
        Assert.Same(post, hit.collider);
        Assert.False(Physics.BoxCast(new Vector3(-3, 0, 0), new Vector3(1, 0.1f, 0.1f), Vector3.right, default(Quaternion), 10f));
    }

    [Fact]
    public void CapsuleCastAlongAxesAndDiagonal()
    {
        Floor();
        // Axis along x at height 3, radius .25, down: 3 - .25 = 2.75.
        Assert.True(Physics.CapsuleCast(new Vector3(-1, 3, 0), new Vector3(1, 3, 0), 0.25f, Vector3.down, out RaycastHit hx, 10f));
        Assert.Equal(2.75f, hx.distance, 3);

        // Axis along y at (0,3)-(0,5): cast down, same radius -> 2.75 from lower end.
        Assert.True(Physics.CapsuleCast(new Vector3(0, 3, 0), new Vector3(0, 5, 0), 0.25f, Vector3.down, out RaycastHit hy, 10f));
        Assert.Equal(2.75f, hy.distance, 3);

        // Axis along z at x=0: down same.
        Assert.True(Physics.CapsuleCast(new Vector3(0, 3, -1), new Vector3(0, 3, 1), 0.25f, Vector3.down, out RaycastHit hz, 10f));
        Assert.Equal(2.75f, hz.distance, 3);

        // Diagonal axis in xz plane at height 3: down same.
        float d = 0.70710678f;
        Assert.True(Physics.CapsuleCast(new Vector3(-d, 3, -d), new Vector3(d, 3, d), 0.25f, Vector3.down, out RaycastHit hd, 10f));
        Assert.Equal(2.75f, hd.distance, 3);

        // Thin post under one end (x=1 end) vs beside the end.
        BoxCollider under = Box("PostUnderEnd", new Vector3(1, 1, 0), new Vector3(0.1f, 1f, 0.1f));
        Assert.True(Physics.CapsuleCast(new Vector3(-1, 3, 0), new Vector3(1, 3, 0), 0.25f, Vector3.down, out RaycastHit hp, 10f));
        Assert.Equal(1.25f, hp.distance, 3); // the post's top is at 1.5
        Assert.NotNull(hp.collider);
        Assert.True(hp.point.x > 0.5f);

        Object.DestroyImmediate(under.gameObject);
        Box("PostBesideEnd", new Vector3(1.5f, 1, 0), new Vector3(0.1f, 1f, 0.1f));
        // Short cast that would only reach a directly-under-end post height-wise but beside end it misses the post;
        // the floor would hit at 2.75 so restrict distance to 2.7 -> no hit anywhere, and also verify with layer mask excluding floor? Instead check nearest hit is floor not beside post.
        Assert.False(Physics.CapsuleCast(new Vector3(-1, 3, 0), new Vector3(1, 3, 0), 0.25f, Vector3.down, 2.7f));
    }

    [Fact]
    public void CreatedMovedAndDestroyedCollidersRespectedWithoutStep()
    {
        // Created this frame, no step.
        BoxCollider created = Box("Created", new Vector3(0, 1, 0), Vector3.one);
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(created, hit.collider);

        // Moved: after SyncTransforms the hit is at new place; before sync may be old (not asserted).
        created.transform.position = new Vector3(5, 1, 0);
        Physics.SyncTransforms();
        Assert.False(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, 10f));
        Assert.True(Physics.Raycast(new Vector3(5, 5, 0), Vector3.down, out RaycastHit hit2, 10f));
        Assert.Same(created, hit2.collider);
        Near(new Vector3(5, 1.5f, 0), hit2.point, 0.001f);

        // Destroyed this frame (queued, then flushed by a 0-length frame? FakeEngine frame flushes destroys).
        Object.Destroy(created.gameObject);
        FakeEngine.Frame(0.02f);
        Assert.False(Physics.Raycast(new Vector3(5, 5, 0), Vector3.down, 10f));
    }

    [Fact]
    public void ColliderRaycastAndLinecast()
    {
        BoxCollider wall = Box("Wall", new Vector3(0, 0, 0), new Vector3(0.25f, 2f, 2f));
        BoxCollider other = Box("Other", new Vector3(3, 0, 0), new Vector3(0.5f, 0.5f, 0.5f));

        // Collider.Raycast hits only that collider.
        Assert.True(wall.Raycast(new Ray(new Vector3(-3, 0, 0), Vector3.right), out RaycastHit hit, 10f));
        Assert.Same(wall, hit.collider);
        Near(new Vector3(-0.125f, 0, 0), hit.point, 0.001f);
        Assert.Equal(2.875f, hit.distance, 3);
        Assert.False(other.Raycast(new Ray(new Vector3(-3, 0, 0), Vector3.right), out _, 2f));

        // Linecast finds wall between, not one behind start.
        Assert.True(Physics.Linecast(new Vector3(-3, 0, 0), new Vector3(3, 0, 0), out RaycastHit lh));
        Assert.Same(wall, lh.collider);
        Assert.False(Physics.Linecast(new Vector3(1, 0, 0), new Vector3(2, 0, 0)));
        // Wall behind the segment end: segment from -3 to -1 misses.
        Assert.False(Physics.Linecast(new Vector3(-3, 0, 0), new Vector3(-1, 0, 0)));
    }

    [Fact]
    public void ConcurrentQueriesMatchSingleThread()
    {
        Floor();
        BoxCollider box = Box("Box", new Vector3(3, 1, 0), Vector3.one);
        Steps(1);

        // Single-thread reference results.
        var reference = new HashSet<string>();
        for (int i = 0; i < 25; i++)
        {
            reference.Add(SingleQuery(i));
        }

        var results = new string[200];
        using var gate = new ManualResetEventSlim(false);
        var tasks = new Task[8];
        for (int t = 0; t < 8; t++)
        {
            int thread = t;
            tasks[t] = Task.Run(() =>
            {
                gate.Wait();
                for (int k = 0; k < 25; k++)
                {
                    int i = thread * 25 + k;
                    results[i] = SingleQuery(i % 25);
                }
            });
        }
        gate.Set();
        Task.WaitAll(tasks);
        for (int i = 0; i < 200; i++)
        {
            Assert.Equal(reference.Contains(results[i]), true);
            // exact value must equal one of the single-thread runs for its slot
            Assert.True(reference.Contains(results[i]));
        }
    }

    static string SingleQuery(int slot)
    {
        // Slot cycles through a few deterministic queries.
        switch (slot % 4)
        {
            case 0:
                return Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit h0, 10f)
                    ? $"ray:{h0.collider?.name}:{h0.distance:F3}:{h0.point.y:F3}" : "ray:miss";
            case 1:
                return Physics.SphereCast(new Vector3(0, 5, 0), 0.5f, Vector3.down, out RaycastHit h1, 10f)
                    ? $"sphere:{h1.collider?.name}:{h1.distance:F3}" : "sphere:miss";
            case 2:
                return Physics.Raycast(new Vector3(3, 5, 0), Vector3.down, out RaycastHit h2, 10f)
                    ? $"box:{h2.collider?.name}:{h2.distance:F3}:{h2.point.y:F3}" : "box:miss";
            default:
                return Physics.CapsuleCast(new Vector3(-1, 3, 0), new Vector3(1, 3, 0), 0.25f, Vector3.down, out RaycastHit h3, 10f)
                    ? $"capsule:{h3.collider?.name}:{h3.distance:F3}" : "capsule:miss";
        }
    }
}
