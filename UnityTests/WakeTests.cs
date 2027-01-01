using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

/// <summary>A sleeping body must notice when its support goes away.</summary>
public sealed class WakeTests : World
{
    static (BoxCollider Shelf, Rigidbody Body) SleepingBoxOnAShelf()
    {
        BoxCollider shelf = Box("Shelf", new Vector3(0, 5, 0), new Vector3(4, 1, 4));
        Rigidbody body = DynamicBox("Box", new Vector3(0, 6.05f, 0));
        Steps(250);
        Assert.True(body.IsSleeping());
        return (shelf, body);
    }

    static void Falls(Rigidbody body)
    {
        Steps(30);
        Assert.True(body.transform.position.y < 5.7f, $"still at {body.transform.position.y}");
    }

    [Fact] public void ShelfDisabled() { var (shelf, body) = SleepingBoxOnAShelf(); shelf.enabled = false; Falls(body); }
    [Fact] public void ShelfDestroyed() { var (shelf, body) = SleepingBoxOnAShelf(); Object.Destroy(shelf.gameObject); Falls(body); }
    [Fact] public void ShelfMoved() { var (shelf, body) = SleepingBoxOnAShelf(); shelf.transform.position = new Vector3(50, 0, 0); Falls(body); }
    [Fact] public void ShelfShrunk() { var (shelf, body) = SleepingBoxOnAShelf(); shelf.size = new Vector3(4, 0.2f, 4); Falls(body); }
    [Fact] public void ShelfTurnedIntoATrigger() { var (shelf, body) = SleepingBoxOnAShelf(); shelf.isTrigger = true; Falls(body); }
}
