using System.Linq;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class OverlapTests : World
{
    // Half-angle quaternions (brief: HALF angle; never Inverse/Euler/AngleAxis).
    // 90 deg about Y: sin(45)=cos(45)=0.7071068. 45 deg about Y: sin(22.5)=0.3826834, cos(22.5)=0.9238795.
    // 45 deg about Z: same about Z. 90 deg about Z: sin(45)=cos(45)=0.7071068 about Z.
    static readonly Quaternion Q90Y = new(0f, 0.7071068f, 0f, 0.7071068f);
    static readonly Quaternion Q45Y = new(0f, 0.3826834f, 0f, 0.9238795f);
    static readonly Quaternion Q45Z = new(0f, 0f, 0.3826834f, 0.9238795f);
    static readonly Quaternion Q90Z = new(0f, 0f, 0.7071068f, 0.7071068f);

    static SphereCollider SphereAt(string name, Vector3 position, float radius)
    {
        var go = new GameObject(name);
        go.transform.position = position;
        var sphere = go.AddComponent<SphereCollider>();
        sphere.radius = radius;
        return sphere;
    }

    static CapsuleCollider CapsuleAt(string name, Vector3 position, float radius, float height)
    {
        var go = new GameObject(name);
        go.transform.position = position;
        var capsule = go.AddComponent<CapsuleCollider>();
        capsule.radius = radius;
        capsule.height = height;
        return capsule;
    }

    [Fact]
    public void OverlapQueries_FindOnlyWhatTouches_TriggersAndLayerMask()
    {
        BoxCollider near = Box("Near", new Vector3(1.5f, 0f, 0f), Vector3.one);          // x in [1,2]
        BoxCollider far = Box("Far", new Vector3(10f, 0f, 0f), Vector3.one);             // x in [9.5,10.5]
        BoxCollider trigger = Box("Trigger", new Vector3(-1.5f, 0f, 0f), Vector3.one);   // x in [-2,-1]
        trigger.isTrigger = true;
        BoxCollider masked = Box("Masked", new Vector3(0f, 1.5f, 0f), Vector3.one);      // y in [1,2]
        masked.gameObject.layer = 5;

        // Sphere radius 2 at origin reaches x=[-2,2] (touching trigger at -1.. okay: trigger face at -1 < 2, inside)
        // and y=2 face touches at exactly 2: use radius 1.9 to keep masked clearly inside for overlap, mask excludes it.
        Collider[] hits = Physics.OverlapSphere(Vector3.zero, 1.9f);
        Assert.Contains(near, hits);
        Assert.Contains(trigger, hits);            // UseGlobal + queriesHitTriggers default true
        Assert.DoesNotContain(far, hits);
        Assert.Single(hits, c => c == near);
        Assert.Single(hits, c => c == trigger);

        // Trigger interaction Ignore drops the trigger; Collide keeps it.
        Assert.DoesNotContain(trigger, Physics.OverlapSphere(Vector3.zero, 1.9f, Physics.AllLayers, QueryTriggerInteraction.Ignore));
        Assert.Contains(trigger, Physics.OverlapSphere(Vector3.zero, 1.9f, Physics.AllLayers, QueryTriggerInteraction.Collide));

        // Layer mask: only layer 5.
        Collider[] layer5 = Physics.OverlapSphere(Vector3.zero, 1.9f, 1 << 5);
        Assert.Contains(masked, layer5);
        Assert.DoesNotContain(near, layer5);
        Assert.DoesNotContain(trigger, layer5);

        // OverlapBox axis-aligned, half extents (2,2,2): reaches near and masked, not far.
        Collider[] boxHits = Physics.OverlapBox(Vector3.zero, new Vector3(2f, 2f, 2f));
        Assert.Contains(near, boxHits);
        Assert.Contains(masked, boxHits);
        Assert.DoesNotContain(far, boxHits);
        Assert.Equal(boxHits.Length, boxHits.Distinct().Count());

        // OverlapBox rotated 45 deg about Y, centred at (3,0,0) (above "near", x in [1,2]):
        // half extents (1.0,1,0.05). Axis-aligned it spans x in [2,4] -> overlaps near (x>=1... face at 2 touches near's right face 2).
        // Rotated 45 deg about Y it spans x in [3-0.742, 3+0.742] = [2.258,3.742] -> clear of near (right face 2).
        Assert.True(Physics.CheckBox(new Vector3(3f, 0f, 0f), new Vector3(1.0f, 1f, 0.05f)));
        Assert.False(Physics.CheckBox(new Vector3(3f, 0f, 0f), new Vector3(1.0f, 1f, 0.05f), Q45Y));
        Collider[] rotBox = Physics.OverlapBox(new Vector3(3f, 0f, 0f), new Vector3(1.0f, 1f, 0.05f), Q45Y);
        Assert.DoesNotContain(near, rotBox);
        Assert.Contains(near, Physics.OverlapBox(new Vector3(3f, 0f, 0f), new Vector3(1.0f, 1f, 0.05f)));

        // OverlapCapsule along x from (-1.5,0,0) to (1.5,0,0), radius 0.3: reaches near (x>=1) and trigger (x<=-1), not far, not masked (y face at 1 > 0.3).
        Collider[] capHits = Physics.OverlapCapsule(new Vector3(-1.5f, 0f, 0f), new Vector3(1.5f, 0f, 0f), 0.3f);
        Assert.Contains(near, capHits);
        Assert.Contains(trigger, capHits);
        Assert.DoesNotContain(far, capHits);
        Assert.DoesNotContain(masked, capHits);
        Assert.DoesNotContain(trigger, Physics.OverlapCapsule(new Vector3(-1.5f, 0f, 0f), new Vector3(1.5f, 0f, 0f), 0.3f, Physics.AllLayers, QueryTriggerInteraction.Ignore));
    }

    [Fact]
    public void OverlapSphere_CompoundColliderCountedOnce()
    {
        // One rigidbody with two box colliders (compound). Both parts inside the query sphere.
        var root = new GameObject("Compound");
        root.transform.position = Vector3.zero;
        root.AddComponent<Rigidbody>();
        var partA = new GameObject("PartA");
        partA.transform.SetParent(root.transform, worldPositionStays: false);
        partA.transform.localPosition = new Vector3(0.5f, 0f, 0f);
        var colA = partA.AddComponent<BoxCollider>();
        colA.size = Vector3.one;
        var partB = new GameObject("PartB");
        partB.transform.SetParent(root.transform, worldPositionStays: false);
        partB.transform.localPosition = new Vector3(-0.5f, 0f, 0f);
        var colB = partB.AddComponent<BoxCollider>();
        colB.size = Vector3.one;

        Collider[] hits = Physics.OverlapSphere(Vector3.zero, 2f);
        // Each physical collider at most once: the two parts are distinct colliders, one entry each.
        Assert.Equal(1, hits.Count(c => c == colA));
        Assert.Equal(1, hits.Count(c => c == colB));
        Assert.Equal(hits.Length, hits.Distinct().Count());
    }

    [Fact]
    public void OverlapSphereNonAlloc_FillsAtMostArrayAndReturnsCount()
    {
        Box("A", new Vector3(1f, 0f, 0f), Vector3.one);
        Box("B", new Vector3(-1f, 0f, 0f), Vector3.one);
        Box("C", new Vector3(0f, 1f, 0f), Vector3.one);
        Box("D", new Vector3(0f, -1f, 0f), Vector3.one);
        Box("E", new Vector3(0f, 0f, 1f), Vector3.one);

        var results = new Collider[3];
        int n = Physics.OverlapSphereNonAlloc(Vector3.zero, 2f, results);
        Assert.Equal(3, n);
        Assert.All(results, c => Assert.NotNull(c));
        Assert.Equal(n, results.Distinct().Count());

        var big = new Collider[16];
        int m = Physics.OverlapSphereNonAlloc(Vector3.zero, 2f, big);
        Assert.Equal(5, m);
        Assert.Equal(m, big.Take(m).Distinct().Count());
    }

    [Fact]
    public void OverlapSphere_MoreThan1000SmallColliders_ReturnsAll()
    {
        for (int i = 0; i < 1100; i++)
            Box("S" + i, new Vector3(i * 0.1f - 55f, 0f, 0f), Vector3.one * 0.05f);

        Collider[] hits = Physics.OverlapSphere(Vector3.zero, 60f);
        Assert.Equal(1100, hits.Length);
        Assert.Equal(hits.Length, hits.Distinct().Count());
    }

    [Fact]
    public void CheckQueries_AgreeWithOverlaps()
    {
        BoxCollider target = Box("Target", new Vector3(3f, 0f, 0f), Vector3.one); // x in [2.5,3.5]

        // Sphere at origin radius 2: gap 0.5 -> false. Radius 3 -> true.
        Assert.False(Physics.CheckSphere(Vector3.zero, 2f));
        Assert.True(Physics.CheckSphere(Vector3.zero, 3f));
        Assert.Contains(target, Physics.OverlapSphere(Vector3.zero, 3f));
        Assert.DoesNotContain(target, Physics.OverlapSphere(Vector3.zero, 2f));

        // Box half (2,1,1) reaches x=2 < 2.5 -> false; half (3,1,1) reaches 3 -> true.
        Assert.False(Physics.CheckBox(Vector3.zero, new Vector3(2f, 1f, 1f)));
        Assert.True(Physics.CheckBox(Vector3.zero, new Vector3(3f, 1f, 1f)));

        // Capsule (0,0,0)->(2,0,0) r0.4 reaches x=2.4 < 2.5 -> false; r0.6 reaches 2.6 -> true.
        Assert.False(Physics.CheckCapsule(Vector3.zero, new Vector3(2f, 0f, 0f), 0.4f));
        Assert.True(Physics.CheckCapsule(Vector3.zero, new Vector3(2f, 0f, 0f), 0.6f));
        Assert.Contains(target, Physics.OverlapCapsule(Vector3.zero, new Vector3(2f, 0f, 0f), 0.6f));
    }

    [Fact]
    public void ComputePenetration_GivenPosesOverlapByPointTwoAlongX()
    {
        // Transforms say far apart; GIVEN poses overlap by 0.2 along x.
        BoxCollider a = Box("A", new Vector3(100f, 0f, 0f), Vector3.one);   // size 1: x in [-0.5,0.5] at origin
        BoxCollider b = Box("B", new Vector3(-100f, 0f, 0f), Vector3.one);  // at (0.8,0,0): x in [0.3,1.3]
        // Overlap along x: a right face 0.5, b left face 0.3 -> penetration 0.2. Direction from b to a = (-1,0,0).
        bool hit = Physics.ComputePenetration(a, Vector3.zero, Quaternion.identity, b, new Vector3(0.8f, 0f, 0f), Quaternion.identity, out Vector3 dir, out float dist);
        Assert.True(hit);
        Assert.InRange(dist, 0.18f, 0.22f);
        Near(new Vector3(-1f, 0f, 0f), dir.normalized, 0.02f);

        // Moving a by dir*dist just separates: center 0 + (-1)*0.2 = -0.2 -> a x in [-0.7,0.3], touching b at 0.3.
        Assert.False(Physics.ComputePenetration(a, dir * dist, Quaternion.identity, b, new Vector3(0.8f, 0f, 0f), Quaternion.identity, out _, out _));

        // Apart at given poses: false.
        Assert.False(Physics.ComputePenetration(a, new Vector3(5f, 0f, 0f), Quaternion.identity, b, new Vector3(0.8f, 0f, 0f), Quaternion.identity, out _, out _));
    }

    [Fact]
    public void ComputePenetration_DisabledAndInactiveCollidersStillWork()
    {
        BoxCollider a = Box("A", Vector3.zero, Vector3.one);
        BoxCollider b = Box("B", new Vector3(0.8f, 0f, 0f), Vector3.one);
        a.enabled = false;
        Assert.True(Physics.ComputePenetration(a, Vector3.zero, Quaternion.identity, b, new Vector3(0.8f, 0f, 0f), Quaternion.identity, out Vector3 dir, out float dist));
        Assert.InRange(dist, 0.18f, 0.22f);
        Near(new Vector3(-1f, 0f, 0f), dir.normalized, 0.02f);

        BoxCollider c = Box("C", Vector3.zero, Vector3.one);
        c.gameObject.SetActive(false);
        Assert.True(Physics.ComputePenetration(c, Vector3.zero, Quaternion.identity, b, new Vector3(0.8f, 0f, 0f), Quaternion.identity, out Vector3 dir2, out float dist2));
        Assert.InRange(dist2, 0.18f, 0.22f);
        Near(new Vector3(-1f, 0f, 0f), dir2.normalized, 0.02f);
    }

    [Fact]
    public void ComputePenetration_CapsuleRadiusChangeRespectedImmediately()
    {
        CapsuleCollider cap = CapsuleAt("Cap", Vector3.zero, 0.5f, 2f); // height 2 incl caps, axis Y, radius 0.5
        BoxCollider b = Box("B", new Vector3(1.1f, 0f, 0f), Vector3.one); // x in [0.6,1.6]
        // Capsule surface at x=0.5, box face at 0.6: gap 0.1 -> no penetration.
        Assert.False(Physics.ComputePenetration(cap, Vector3.zero, Quaternion.identity, b, new Vector3(1.1f, 0f, 0f), Quaternion.identity, out _, out _));

        cap.radius = 0.7f; // surface x=0.7 inside box (face 0.6): penetration 0.1 along x, dir from b to cap = (-1,0,0)
        bool hit = Physics.ComputePenetration(cap, Vector3.zero, Quaternion.identity, b, new Vector3(1.1f, 0f, 0f), Quaternion.identity, out Vector3 dir, out float dist);
        Assert.True(hit);
        Assert.InRange(dist, 0.08f, 0.12f);
        Near(new Vector3(-1f, 0f, 0f), dir.normalized, 0.02f);
    }

    [Fact]
    public void ClosestPoint_BoxAndSphereSurfaceInsideAndRotated()
    {
        BoxCollider box = Box("Box", Vector3.zero, new Vector3(2f, 2f, 2f)); // [-1,1]^3
        Near(new Vector3(1f, 0f, 0f), box.ClosestPoint(new Vector3(5f, 0f, 0f)), 0.02f);
        Near(new Vector3(1f, 1f, 1f), box.ClosestPoint(new Vector3(5f, 5f, 5f)), 0.02f);
        Near(new Vector3(0.2f, -0.3f, 0.4f), box.ClosestPoint(new Vector3(0.2f, -0.3f, 0.4f)), 0.02f); // inside: itself

        SphereCollider sphere = SphereAt("Sphere", new Vector3(10f, 0f, 0f), 2f);
        Near(new Vector3(12f, 0f, 0f), sphere.ClosestPoint(new Vector3(15f, 0f, 0f)), 0.02f);
        Near(new Vector3(10f, 0f, 0f), sphere.ClosestPoint(new Vector3(10f, 0f, 0f)), 0.02f); // centre inside: itself

        // Rotated box: size (2,2,2) at origin rotated 45 deg about Z. Point (3,0,0) outside.
        // Local frame (rotate -45 about Z): point (3*cos45, -3*sin45,0)=(2.121,-2.121,0) -> clamp to (1,-1,0)
        // -> world: x = 1*cos45 - (-1)*sin45 = 1.414, y = 1*sin45 + (-1)*cos45 = 0. So (1.414,0,0).
        BoxCollider rot = Box("Rot", new Vector3(20f, 0f, 0f), new Vector3(2f, 2f, 2f));
        rot.gameObject.transform.localRotation = Q45Z;
        Near(new Vector3(21.4142f, 0f, 0f), rot.ClosestPoint(new Vector3(23f, 0f, 0f)), 0.02f);
        Near(new Vector3(20.2f, 0.1f, 0f), rot.ClosestPoint(new Vector3(20.2f, 0.1f, 0f)), 0.02f); // inside rotated box: itself

        // Physics.ClosestPoint uses the GIVEN pose, not the Transform (box transform is at origin).
        Near(new Vector3(6f, 0f, 0f), Physics.ClosestPoint(new Vector3(9f, 0f, 0f), box, new Vector3(5f, 0f, 0f), Quaternion.identity), 0.02f);
        // Given pose rotated 90 deg about Z, size (4,2,2): long axis now along Y. Point above at (0,5,0)+... centre (0,0,0):
        // local (+90 inverse): (0,5,0)->(5,0,0) clamp (2,0,0) -> world (0,2,0).
        BoxCollider longBox = Box("Long", new Vector3(100f, 0f, 0f), new Vector3(4f, 2f, 2f));
        Near(new Vector3(0f, 2f, 0f), Physics.ClosestPoint(new Vector3(0f, 5f, 0f), longBox, Vector3.zero, Q90Z), 0.02f);
    }

    [Fact]
    public void Bounds_RotatedScaledBoxAndClosestPointOnBounds()
    {
        // Box size (2,2,2) at (10,0,0), scale (2,1,1), rotated 45 deg about Z.
        // World half extents: local half (after scale) = (2,1,1). Rotated 45 about Z:
        // ex = 2*cos45 + 1*sin45 = 3*0.7071 = 2.121; ey = 2*sin45 + 1*cos45 = 2.121; ez = 1.
        BoxCollider box = Box("B", new Vector3(10f, 0f, 0f), new Vector3(2f, 2f, 2f));
        box.gameObject.transform.localScale = new Vector3(2f, 1f, 1f);
        box.gameObject.transform.localRotation = Q45Z;

        Bounds b = box.bounds;
        Near(new Vector3(10f, 0f, 0f), b.center, 0.02f);
        Assert.InRange(b.extents.x, 2.10f, 2.14f);
        Assert.InRange(b.extents.y, 2.10f, 2.14f);
        Assert.InRange(b.extents.z, 0.98f, 1.02f);
        Near(new Vector3(7.879f, -2.121f, -1f), b.min, 0.02f);
        Near(new Vector3(12.121f, 2.121f, 1f), b.max, 0.02f);

        Near(b.max, box.ClosestPointOnBounds(new Vector3(100f, 100f, 100f)), 0.001f);
        Near(new Vector3(10f, 0f, 0f), box.ClosestPointOnBounds(new Vector3(10f, 0f, 0f)), 0.001f);
    }

    [Fact]
    public void IgnoreCollision_FallsThroughIgnoredLandsOnOther_QueriesStillFind_AndReenable()
    {
        // Floor A (ignored) at top y=0 over x in [-5,5]; floor B solid top y=-3 spans wide.
        BoxCollider floorA = Box("FloorA", new Vector3(0f, -0.5f, 0f), new Vector3(10f, 1f, 10f));
        BoxCollider floorB = Box("FloorB", new Vector3(0f, -3.5f, 0f), new Vector3(100f, 1f, 100f));
        Rigidbody body = DynamicBox("Box", new Vector3(0f, 2f, 0f)); // size 1, starts y=2

        Physics.IgnoreCollision(body.GetComponent<BoxCollider>(), floorA);
        Assert.True(Physics.GetIgnoreCollision(body.GetComponent<BoxCollider>(), floorA));

        // Queries still find both colliders despite the ignore.
        // Query sphere radius 3 at (0,1,0) reaches the falling box (centre y=2, bottom 1.5)
        // and floorA (top y=0): both are found although the pair is ignored for collision.
        Collider[] hits = Physics.OverlapSphere(new Vector3(0f, 1f, 0f), 3f);
        Assert.Contains(floorA, hits);
        Assert.Contains(body.GetComponent<BoxCollider>(), hits);

        Steps(120);
        // Falls through A, lands on B: B top -3, box half 0.5 -> rest y = -2.5.
        Near(new Vector3(0f, -2.5f, 0f), body.transform.position, 0.05f);

        // Re-enable collision, teleport box above A again: it must land on A (rest y=0.5).
        Physics.IgnoreCollision(body.GetComponent<BoxCollider>(), floorA, false);
        Assert.False(Physics.GetIgnoreCollision(body.GetComponent<BoxCollider>(), floorA));
        body.transform.position = new Vector3(0f, 2f, 0f);
        Steps(120);
        Near(new Vector3(0f, 0.5f, 0f), body.transform.position, 0.05f);
    }

    [Fact]
    public void IgnoreLayerCollision_GetAndPhysicalEffect()
    {
        Assert.False(Physics.GetIgnoreLayerCollision(6, 7));

        // Floor on layer 6, box on layer 7. Ignore 6<->7: box falls through to floor on layer 0.
        BoxCollider floor6 = Box("Floor6", new Vector3(0f, -0.5f, 0f), new Vector3(10f, 1f, 10f));
        floor6.gameObject.layer = 6;
        BoxCollider floor0 = Box("Floor0", new Vector3(0f, -3.5f, 0f), new Vector3(100f, 1f, 100f)); // layer 0 (default)
        Rigidbody body = DynamicBox("Box", new Vector3(0f, 2f, 0f));
        body.GetComponent<BoxCollider>().gameObject.layer = 7;

        Physics.IgnoreLayerCollision(6, 7);
        Assert.True(Physics.GetIgnoreLayerCollision(6, 7));
        Assert.True(Physics.GetIgnoreLayerCollision(7, 6));

        Steps(120);
        Near(new Vector3(0f, -2.5f, 0f), body.transform.position, 0.05f);

        // Queries still find the layer-6 floor (ignore affects collision, not queries).
        Assert.Contains(floor6, Physics.OverlapSphere(new Vector3(0f, -0.5f, 0f), 1f));
        Assert.Contains(floor0, Physics.OverlapSphere(new Vector3(0f, -3f, 0f), 1f));

        Physics.IgnoreLayerCollision(6, 7, false);
        Assert.False(Physics.GetIgnoreLayerCollision(6, 7));
        body.transform.position = new Vector3(0f, 2f, 0f);
        Steps(120);
        Near(new Vector3(0f, 0.5f, 0f), body.transform.position, 0.05f);
    }
}
