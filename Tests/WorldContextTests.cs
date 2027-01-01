using System.Numerics; using Xunit;
namespace AxlePhysics.Tests;
public class WorldContextTests
{
    [Fact] public void BallComesToRestOnBox() { using var w = new TestWorld(); w.Box(new(1), new(5, 1, 5), default); var b = w.Ball(new(2), 0.5f, new(0, 4, 0)); w.Step(150); Assert.InRange(w.PositionOf(b).Y, 1.45f, 1.52f); }
    [Fact] public void IgnoredLayersPassThroughEachOther() { using var w = new TestWorld(); w.Context.Layers.SetCollides(3, 4, false); w.Box(new(1), new(5, 1, 5), default, layer: 3); var b = w.Ball(new(2), 0.5f, new(0, 4, 0), layer: 4); w.Step(150); Assert.True(w.PositionOf(b).Y < -5); Assert.False(w.Context.Layers.Collides(4, 3)); }
    [Fact] public void TwentyWorldsInARowStartAndStop() { for (int i = 0; i < 20; i++) { using var w = new TestWorld(); w.Ball(new(1), 1, default); w.Step(2); } }
    [Fact] public void MapResolvesOnlyTheCurrentBody() { using var w = new TestWorld(); var b = w.Ball(new(7), 1, default); Assert.Equal(new ColliderId(7), w.Context.Colliders.Resolve(b, 0)); w.Context.Colliders.Remove(b); Assert.Equal(default, w.Context.Colliders.Resolve(b, 0)); }
}
