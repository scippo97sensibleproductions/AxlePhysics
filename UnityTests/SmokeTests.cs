using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class SmokeTests : World
{
    [Fact]
    public void BoxFallsAndRestsOnTheFloor()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 2, 0));
        Steps(10);
        Assert.InRange(body.transform.position.y, 1.75f, 1.85f);
        Steps(150);
        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.03f);
    }

    [Fact]
    public void RaycastHitsTheFloor()
    {
        BoxCollider floor = Floor();
        Assert.True(Physics.Raycast(new Vector3(0, 5, 0), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(floor, hit.collider);
        Assert.Equal(5f, hit.distance, 3);
    }

    [Theory]
    [InlineData(1, 0, 0)] [InlineData(0, 0, 1)] [InlineData(0, -1, 0)] [InlineData(0.6f, 0.8f, 0)]
    public void CapsuleCastPointsAlongItsAxis(float x, float y, float z)
    {
        Vector3 axis = new(x, y, z);
        Box("Target", axis * 5f, Vector3.one * 0.2f);
        Assert.True(Physics.CheckCapsule(Vector3.zero, axis * 4.9f, 0.1f));
        Assert.False(Physics.CheckCapsule(Vector3.zero, axis * -4.9f, 0.1f));
    }

    [Fact]
    public void PlayCanStopAndStartAgain()
    {
        Floor();
        Rigidbody body = DynamicBox("Box", new Vector3(0, 1, 0));
        Steps(5);
        PhysicsRuntime.Shutdown();
        Steps(100);
        Near(new Vector3(0, 0.5f, 0), body.transform.position, 0.03f);
    }

    [Fact]
    public void AThousandWatchedObjectsGrowTheArrays()
    {
        for (int i = 0; i < 1000; i++) DynamicBox("Box", new Vector3(i * 3, 100, 0));
        Steps(3);
        foreach (GameObject go in GameObject.AllObjects) Assert.True(go.transform.position.y < 100f);
    }
}
