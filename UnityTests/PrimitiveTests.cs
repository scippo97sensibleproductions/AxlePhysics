using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class PrimitiveTests : World
{
    [Theory]
    [InlineData(PrimitiveType.Cube, 0.5f)] [InlineData(PrimitiveType.Sphere, 0.5f)] [InlineData(PrimitiveType.Capsule, 1f)]
    [InlineData(PrimitiveType.Cylinder, 1f)] [InlineData(PrimitiveType.Plane, 0f)]
    public void PrimitivesCarryOurColliderOnly(PrimitiveType type, float top)
    {
        GameObject made = PhysicsPrimitives.Create(type); Steps(1);
        Assert.Null(made.GetComponent<BuiltInCollider>()); Assert.NotNull(made.GetComponent<MeshFilter>()); Assert.NotNull(made.GetComponent<Renderer>());
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(made.GetComponent<Collider>(), hit.collider); Assert.InRange(hit.point.y, top - 0.01f, top + 0.01f);
    }
}
