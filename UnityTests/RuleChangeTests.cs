using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>Jolt reuses the contact of a pair that lies still. A rule that changes must reach such a pair too.</summary>
public sealed class RuleChangeTests : World
{
    static int JoltLayer(BodyId body) => PhysicsRuntime.World.Bodies.LayerOf(body);

    (Collider floor, Rigidbody box) Resting()
    {
        Collider floor = Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 0.5f, 0f));
        box.sleepThreshold = 0f;
        box.gameObject.layer = 8;
        Steps(60);
        Assert.InRange(box.transform.position.y, 0.47f, 0.51f);
        return (floor, box);
    }

    [Fact]
    public void SwitchingLayerZeroOffLeavesTheOtherLayersAlone()
    {
        try
        {
            Physics.IgnoreLayerCollision(0, 0);
            var (floor, box) = Resting();
            box.gameObject.layer = 0;
            box.position = new Vector3(0f, 0.5f, 0f);
            Steps(20);
            Assert.True(box.transform.position.y < 0.2f, $"layer 0 still held at {box.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(0, 0, false); }
    }

    [Fact]
    public void IgnoringACollisionDropsABoxThatAlreadyRests()
    {
        var (floor, box) = Resting();
        Physics.IgnoreCollision(floor, box.GetComponent<Collider>());
        Steps(20);
        Assert.True(box.transform.position.y < 0.2f, $"still held at {box.transform.position.y}");
    }

    [Fact]
    public void ExcludedLayersLetGoAndIncludedLayersHold()
    {
        var (floor, box) = Resting();
        box.excludeLayers = 1 << floor.gameObject.layer;
        Steps(5);
        Assert.True(box.transform.position.y < 0.49f, $"Rigidbody.excludeLayers: still held at {box.transform.position.y}");

        box.excludeLayers = 0;
        box.position = new Vector3(0f, 0.5f, 0f);
        box.linearVelocity = Vector3.zero;
        Steps(20);
        Assert.InRange(box.transform.position.y, 0.47f, 0.51f);

        try
        {
            Physics.IgnoreLayerCollision(floor.gameObject.layer, 8);
            floor.includeLayers = 1 << 8;
            Steps(20);
            Assert.InRange(box.transform.position.y, 0.47f, 0.51f);

            // Both sides have a say now: the higher priority decides, and a tie means no contact.
            Collider own = box.GetComponent<Collider>();
            own.excludeLayers = 1 << floor.gameObject.layer;
            floor.layerOverridePriority = 1;
            Steps(20);
            Assert.InRange(box.transform.position.y, 0.47f, 0.51f);
            floor.layerOverridePriority = 0;
            Steps(20);
            Assert.True(box.transform.position.y < 0.2f, $"tie: still held at {box.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(floor.gameObject.layer, 8, false); }
    }

    [Fact]
    public void LayersSetBeforeTheFirstStepCount()
    {
        Collider floor = Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 0.5f, 0f));
        box.GetComponent<Collider>().excludeLayers = 1 << floor.gameObject.layer;
        Steps(20);
        Assert.True(box.transform.position.y < 0.2f, $"held at {box.transform.position.y}");
    }

    [Fact]
    public void UniformBodiesCarryTheirLayerIntoJolt()
    {
        Collider floorCol = Floor();
        floorCol.gameObject.layer = 3;
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 0.5f, 0f));
        box.gameObject.layer = 4;
        try
        {
            Physics.IgnoreLayerCollision(3, 4);
            Steps(20);
            Assert.Equal(3, JoltLayer(floorCol.Host.Body));
            Assert.Equal(4, JoltLayer(box.Host.Body));
            Assert.True(box.transform.position.y < 0.2f, $"ignored layers held it at {box.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(3, 4, false); }
    }

    [Fact]
    public void OnlyTheCollidingChildHoldsTheBody()
    {
        Collider floorCol = Floor();
        floorCol.gameObject.layer = 5;
        var go = new GameObject("Body");
        go.transform.position = new Vector3(0f, 1f, 0f);
        Rigidbody body = go.AddComponent<Rigidbody>();
        body.sleepThreshold = 0f;
        BoxCollider left = Box("Left", new Vector3(-0.5f, 1f, 0f), Vector3.one);
        left.gameObject.layer = 5;
        left.transform.SetParent(go.transform, true);
        BoxCollider right = Box("Right", new Vector3(0.5f, 1f, 0f), Vector3.one);
        right.gameObject.layer = 6;
        right.transform.SetParent(go.transform, true);
        try
        {
            Physics.IgnoreLayerCollision(5, 6);
            Steps(60);
            Assert.Equal(LayerMatrix.PerCollider, JoltLayer(body.Host.Body));
            // Held on the left, sinking through on the right.
            float slope = (body.transform.rotation * Vector3.right).y;
            Assert.True(slope < -0.1f, $"body stayed level, slope {slope}");
            Assert.True(left.transform.position.y > 0.2f, $"left fell to {left.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(5, 6, false); }
    }

    [Fact]
    public void ClearingIncludeLayersLetsTheBoxFall()
    {
        var (floor, box) = Resting();
        try
        {
            Physics.IgnoreLayerCollision(floor.gameObject.layer, 8);
            Collider own = box.GetComponent<Collider>();
            own.includeLayers = 1 << floor.gameObject.layer;
            Steps(20);
            Assert.InRange(box.transform.position.y, 0.47f, 0.51f);

            own.includeLayers = 0;
            Steps(20);
            Assert.True(box.transform.position.y < 0.2f, $"still held at {box.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(floor.gameObject.layer, 8, false); }
    }

    [Fact]
    public void IgnoringLayersAtRuntimeDropsAndUnignoringHoldsAgain()
    {
        var (floor, box) = Resting();
        try
        {
            Physics.IgnoreLayerCollision(floor.gameObject.layer, 8);
            Steps(20);
            Assert.True(box.transform.position.y < 0.2f, $"still held at {box.transform.position.y}");

            Physics.IgnoreLayerCollision(floor.gameObject.layer, 8, false);
            Rigidbody fresh = DynamicBox("Fresh", new Vector3(5f, 0.5f, 0f));
            fresh.gameObject.layer = 8;
            fresh.sleepThreshold = 0f;
            Steps(30);
            Assert.InRange(fresh.transform.position.y, 0.47f, 0.51f);
        }
        finally { Physics.IgnoreLayerCollision(floor.gameObject.layer, 8, false); }
    }

    [Fact]
    public void StaticFloorLayerChangeDropsTheSleepingBox()
    {
        Collider floorCol = Floor();
        floorCol.gameObject.layer = 3;
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 0.5f, 0f));
        box.gameObject.layer = 4;
        box.sleepThreshold = 0.01f;
        Steps(120);
        Assert.InRange(box.transform.position.y, 0.47f, 0.51f);

        try
        {
            Physics.IgnoreLayerCollision(5, 4);
            Steps(5);
            Assert.InRange(box.transform.position.y, 0.47f, 0.51f);
            floorCol.gameObject.layer = 5;
            Steps(30);
            Assert.True(box.transform.position.y < 0.2f, $"still held at {box.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(5, 4, false); }
    }

    [Fact]
    public void SwitchingKinematicKeepsTheLayer()
    {
        Rigidbody box = DynamicBox("Box", new Vector3(0f, 5f, 0f));
        box.gameObject.layer = 7;
        Steps(2);
        Assert.Equal(7, JoltLayer(box.Host.Body));

        box.isKinematic = true;
        Steps(2);
        Assert.Equal(7, JoltLayer(box.Host.Body));

        box.isKinematic = false;
        Steps(2);
        Assert.Equal(7, JoltLayer(box.Host.Body));
    }

    [Fact]
    public void IgnoringALayerPairDropsABoxThatAlreadyRests()
    {
        var (floor, box) = Resting();
        try
        {
            Physics.IgnoreLayerCollision(floor.gameObject.layer, 8);
            Steps(20);
            Assert.True(box.transform.position.y < 0.2f, $"still held at {box.transform.position.y}");
        }
        finally { Physics.IgnoreLayerCollision(floor.gameObject.layer, 8, false); }
    }
}
