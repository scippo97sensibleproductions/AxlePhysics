using System;
using System.Collections;
using UnityEngine;
using Xunit;
namespace AxlePhysics.Unity.Tests;

public sealed class CharacterControllerTests : World
{
    static CharacterController Make(Vector3 position)
    {
        var go = new GameObject("Character");
        go.transform.position = position;
        return go.AddComponent<CharacterController>();
    }

    sealed class HitRecorder : MonoBehaviour
    {
        internal int Count;
        internal ControllerColliderHit Last;
        internal readonly System.Collections.Generic.List<ControllerColliderHit> All = new();
        void OnControllerColliderHit(ControllerColliderHit hit) { Count++; Last = hit; All.Add(hit); }
    }

    sealed class NoArgHitRecorder : MonoBehaviour
    {
        internal int Count;
        void OnControllerColliderHit() { Count++; }
    }

    sealed class CoroutineHitRecorder : MonoBehaviour
    {
        internal bool Started;
        internal IEnumerator OnControllerColliderHit(ControllerColliderHit hit)
        {
            Started = true;
            yield break;
        }
    }

    sealed class Thrower : MonoBehaviour
    {
        void OnControllerColliderHit(ControllerColliderHit hit) => throw new InvalidOperationException("boom");
    }

    sealed class Pusher : MonoBehaviour
    {
        internal int Pushed;
        void OnControllerColliderHit(ControllerColliderHit hit)
        {
            if (hit.rigidbody != null)
            {
                hit.rigidbody.AddForce(-hit.normal * 10f, ForceMode.VelocityChange);
                Pushed++;
            }
        }
    }

    sealed class WallDestroyer : MonoBehaviour
    {
        internal GameObject Target;
        void OnControllerColliderHit(ControllerColliderHit hit) => Destroy(Target);
    }

    sealed class MoverCaller : MonoBehaviour
    {
        internal CharacterController Controller;
        internal int Calls;
        void OnControllerColliderHit(ControllerColliderHit hit)
        {
            Calls++;
            Controller.Move(new Vector3(0f, 0f, 0.01f));
        }
    }

    sealed class TriggerRecorder : MonoBehaviour
    {
        internal int Enters;
        internal int Stays;
        internal int Exits;
        void OnTriggerEnter(Collider other) { Enters++; }
        void OnTriggerStay(Collider other) { Stays++; }
        void OnTriggerExit(Collider other) { Exits++; }
    }

    [Fact]
    public void SimpleMoveFallsOntoFloorAndStandsSkinWidthAbove()
    {
        Floor();
        CharacterController cc = Make(new Vector3(0f, 3f, 0f));
        cc.skinWidth = 0.08f;
        FakeEngine.Frame(0.02f); // sets Time.deltaTime, which SimpleMove integrates with
        bool grounded = false;
        for (int i = 0; i < 200 && !grounded; i++)
        {
            grounded = cc.SimpleMove(new Vector3(0f, 99f, 0f));
            if (grounded) break;
        }
        Assert.True(grounded);
        Assert.True(cc.isGrounded);
        // Capsule centre is at the transform (centre zero); bottom is centre - height/2.
        float bottom = cc.transform.position.y - cc.height * 0.5f;
        Assert.InRange(bottom, cc.skinWidth - 0.002f, cc.skinWidth + 0.002f);
    }

    [Fact]
    public void MoveIntoWallReturnsSidesAndVelocityIsNearZeroSideways()
    {
        Floor();
        Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f)); // face at x=1.5
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.Move(new Vector3(0f, -0.01f, 0f));
        Assert.True(cc.isGrounded);
        // Walk to the wall first; velocity is displacement over deltaTime, so only a move
        // that starts against the wall has near-zero sideways velocity.
        for (int i = 0; i < 60; i++)
            if ((cc.Move(new Vector3(0.1f, -0.01f, 0f)) & CollisionFlags.Sides) != 0) break;
        FakeEngine.Frame(0.02f);
        CollisionFlags flags = cc.Move(new Vector3(0.1f, -0.001f, 0f));
        Assert.True((flags & CollisionFlags.Sides) != 0, $"flags {flags}");
        Assert.True(MathF.Abs(cc.velocity.x) < 0.01f, $"velocity {cc.velocity}");
        float gap = 1.5f - (cc.transform.position.x + cc.radius);
        Assert.InRange(gap, cc.skinWidth - 0.002f, cc.skinWidth + 0.002f);
    }

    [Fact]
    public void FreeMoveVelocityIsMotionOverDeltaTime()
    {
        CharacterController cc = Make(new Vector3(0f, 5f, 0f));
        // No floor: a frame sets deltaTime to 0.02 and steps physics (nothing to step).
        FakeEngine.Frame(0.02f);
        Vector3 before = cc.transform.position;
        CollisionFlags flags = cc.Move(new Vector3(0.2f, -0.1f, 0.05f));
        Assert.Equal(CollisionFlags.None, flags);
        Near(new Vector3(10f, -5f, 2.5f), cc.velocity, 0.01f);
        Near(before + new Vector3(0.2f, -0.1f, 0.05f), cc.transform.position, 0.0001f);
    }

    [Fact]
    public void TransformScaleTwoDoublesTheCapsule()
    {
        Floor();
        CharacterController cc = Make(new Vector3(-2f, 2.08f, 0f));
        cc.transform.localScale = new Vector3(2f, 2f, 2f);
        // Doubled radius 1.0, height 4: wall face at x=1, stops with skin gap from radius 1.
        Box("Wall", new Vector3(1.5f, 2f, 0f), new Vector3(1f, 4f, 4f)); // face at x=1
        CollisionFlags flags = cc.Move(new Vector3(5f, 0f, 0f));
        Assert.True((flags & CollisionFlags.Sides) != 0, $"flags {flags}");
        float gap = 1f - (cc.transform.position.x + 1f);
        Assert.True(gap >= cc.skinWidth - 0.002f && gap <= cc.skinWidth + 0.002f,
            $"gap {gap} pos {cc.transform.position} lossy {cc.transform.lossyScale}");
    }

    [Fact]
    public void BallFallsOntoStandingCharacterAndDoesNotPassThrough()
    {
        Floor();
        CharacterController cc = Make(new Vector3(0f, 1f, 0f)); // capsule spans y 0..2
        Rigidbody ball = DynamicBox("Ball", new Vector3(0f, 4f, 0f), 0.5f);
        Steps(120);
        Assert.True(ball.transform.position.y > 1.8f, $"ball y {ball.transform.position.y}");
    }

    [Fact]
    public void BallPassesThroughWhenDetectCollisionsOff()
    {
        Floor();
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.detectCollisions = false;
        Rigidbody ball = DynamicBox("Ball", new Vector3(0f, 4f, 0f), 0.5f);
        Steps(120);
        // Falls to the floor (centre 0.25) instead of resting on the character.
        Assert.True(ball.transform.position.y < 0.6f, $"ball y {ball.transform.position.y}");
    }

    [Fact]
    public void RaycastHitsTheCharacter()
    {
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        Assert.True(Physics.Raycast(new Vector3(0f, 5f, 0f), Vector3.down, out RaycastHit hit, 10f));
        Assert.Same(cc, hit.collider);
        Assert.InRange(hit.point.y, 1.99f, 2.01f);
    }

    [Fact]
    public void IgnoreCollisionLetsItWalkThroughWall()
    {
        Floor();
        BoxCollider wall = Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f)); // face x=1.5
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        Physics.IgnoreCollision(cc, wall, true);
        try
        {
            cc.Move(new Vector3(0f, -0.01f, 0f));
            CollisionFlags flags = cc.Move(new Vector3(5f, -0.01f, 0f));
            Assert.Equal(CollisionFlags.None, flags & CollisionFlags.Sides);
            Assert.True(cc.transform.position.x > 2f, $"x {cc.transform.position.x}");
        }
        finally { Physics.IgnoreCollision(cc, wall, false); }
    }

    [Fact]
    public void IgnoredLayerPairLetsItWalkThroughWall()
    {
        int layerA = 1, layerB = 2;
        Floor();
        BoxCollider wall = Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        wall.gameObject.layer = layerA;
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.gameObject.layer = layerB;
        Physics.IgnoreLayerCollision(layerA, layerB, true);
        try
        {
            cc.Move(new Vector3(0f, -0.01f, 0f));
            CollisionFlags flags = cc.Move(new Vector3(5f, -0.01f, 0f));
            Assert.Equal(CollisionFlags.None, flags & CollisionFlags.Sides);
            Assert.True(cc.transform.position.x > 2f, $"x {cc.transform.position.x}");
        }
        finally { Physics.IgnoreLayerCollision(layerA, layerB, false); }
    }

    [Fact]
    public void ExcludeLayersLetsItWalkThroughWall()
    {
        int layerB = 2;
        Floor();
        BoxCollider wall = Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        wall.gameObject.layer = layerB;
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.excludeLayers = 1 << layerB;
        cc.Move(new Vector3(0f, -0.01f, 0f));
        CollisionFlags flags = cc.Move(new Vector3(5f, -0.01f, 0f));
        Assert.Equal(CollisionFlags.None, flags & CollisionFlags.Sides);
        Assert.True(cc.transform.position.x > 2f, $"x {cc.transform.position.x}");
    }

    [Fact]
    public void StaticTriggerSendsEnterAndExitWhenWalkingThrough()
    {
        BoxCollider trigger = Box("Trigger", new Vector3(0f, 1f, 0f), new Vector3(2f, 2f, 4f));
        trigger.isTrigger = true;
        CharacterController cc = Make(new Vector3(-3f, 1f, 0f));
        TriggerRecorder rec = cc.gameObject.AddComponent<TriggerRecorder>();
        for (int i = 0; i < 200 && rec.Exits == 0; i++)
        {
            cc.Move(new Vector3(0.1f, 0f, 0f));
            Steps(1);
        }
        Assert.Equal(1, rec.Enters);
        Assert.Equal(1, rec.Exits);
        Assert.True(rec.Stays >= 0);
    }

    [Fact]
    public void HitArrivesWithRightColliderRigidbodyNormalAndMoveDirection()
    {
        Floor();
        Rigidbody wallBody = DynamicBox("WallBody", new Vector3(2f, 1f, 0f), 1f);
        wallBody.transform.position = new Vector3(2f, 1f, 0f);
        wallBody.isKinematic = true;
        wallBody.useGravity = false;
        BoxCollider wallBox = wallBody.GetComponent<BoxCollider>();
        wallBox.size = new Vector3(1f, 2f, 4f);
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        HitRecorder rec = cc.gameObject.AddComponent<HitRecorder>();
        cc.Move(new Vector3(0f, -0.01f, 0f));
        CollisionFlags flags = cc.Move(new Vector3(5f, -0.01f, 0f));
        Assert.True((flags & CollisionFlags.Sides) != 0);
        Assert.True(rec.Count >= 1, $"count {rec.Count}");
        ControllerColliderHit wallHit = null;
        foreach (ControllerColliderHit h in rec.All)
            if (ReferenceEquals(h.collider, wallBox)) wallHit = h;
        Assert.NotNull(wallHit);
        Assert.Same(wallBody, wallHit.rigidbody);
        Assert.Same(cc, wallHit.controller);
        Near(new Vector3(-1f, 0f, 0f), wallHit.normal, 0.05f);
        Near(new Vector3(1f, 0f, 0f), wallHit.moveDirection, 0.05f);
    }

    [Fact]
    public void HandlerThatPushesHitRigidbodyMovesIt()
    {
        Floor();
        Rigidbody box = DynamicBox("Box", new Vector3(3f, 0.5f, 0f), 1f);
        box.useGravity = false;
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        Pusher pusher = cc.gameObject.AddComponent<Pusher>();
        cc.Move(new Vector3(0f, -0.01f, 0f));
        float startX = box.transform.position.x;
        // Walk into the box: the mover stops at it, the handler pushes it +X.
        for (int i = 0; i < 10; i++)
        {
            cc.Move(new Vector3(0.3f, -0.01f, 0f));
            Steps(2);
        }
        Assert.True(pusher.Pushed >= 1, $"pushed {pusher.Pushed}");
        Assert.True(box.transform.position.x > startX + 0.05f, $"box x {box.transform.position.x} from {startX}");
    }

    [Fact]
    public void HandlerThatDestroysWallDoesNoHarm()
    {
        Floor();
        BoxCollider wall = Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        WallDestroyer destroyer = cc.gameObject.AddComponent<WallDestroyer>();
        destroyer.Target = wall.gameObject;
        cc.Move(new Vector3(0f, -0.01f, 0f));
        cc.Move(new Vector3(5f, -0.01f, 0f));
        Object.FlushDestroyed();
        Assert.True(wall.gameObject == null);
        Assert.True(cc.transform.position.x > 0f);
    }

    [Fact]
    public void HandlerThatCallsMoveDoesNoHarm()
    {
        Floor();
        Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        MoverCaller caller = cc.gameObject.AddComponent<MoverCaller>();
        caller.Controller = cc;
        cc.Move(new Vector3(0f, -0.01f, 0f));
        cc.Move(new Vector3(5f, -0.01f, 0f));
        Assert.True(caller.Calls >= 1);
        // The recursive Move moved it a little in Z but the outer move still stopped at the wall.
        Assert.True(MathF.Abs(cc.transform.position.z) > 0f);
        Assert.True(cc.transform.position.x < 1.5f);
    }

    [Fact]
    public void NoArgAndCoroutineHandlersWork()
    {
        Floor();
        Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        NoArgHitRecorder noArg = cc.gameObject.AddComponent<NoArgHitRecorder>();
        CoroutineHitRecorder co = cc.gameObject.AddComponent<CoroutineHitRecorder>();
        cc.Move(new Vector3(0f, -0.01f, 0f));
        cc.Move(new Vector3(5f, -0.01f, 0f));
        Assert.True(noArg.Count >= 1);
        Assert.True(co.Started);
    }

    [Fact]
    public void ExceptionInHandlerIsLoggedAndOthersStillRun()
    {
        ErrorsExpected = true;
        Floor();
        Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.gameObject.AddComponent<Thrower>();
        HitRecorder rec = cc.gameObject.AddComponent<HitRecorder>();
        cc.Move(new Vector3(0f, -0.01f, 0f));
        cc.Move(new Vector3(5f, -0.01f, 0f));
        Assert.True(rec.Count >= 1);
        bool logged = false;
        foreach (var e in Debug.Entries) if (e.Kind == "Exception" && e.Text.Contains("boom")) logged = true;
        Assert.True(logged);
    }

    [Fact]
    public void StepsUpLedge()
    {
        Floor();
        // Ledge: top at 0.25, face at x=1.
        Box("Ledge", new Vector3(2.5f, 0.125f, 0f), new Vector3(3f, 0.25f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.Move(new Vector3(0f, -0.01f, 0f));
        Assert.True(cc.isGrounded);
        for (int i = 0; i < 60; i++)
        {
            cc.Move(new Vector3(0.1f, -0.01f, 0f));
            if (cc.transform.position.x > 2.2f) break;
        }
        Assert.True(cc.transform.position.x > 2.2f, $"x {cc.transform.position.x}");
        float bottom = cc.transform.position.y - cc.height * 0.5f;
        Assert.InRange(bottom, 0.25f + cc.skinWidth - 0.005f, 0.25f + cc.skinWidth + 0.005f);
        Assert.True(cc.isGrounded);
    }

    [Fact]
    public void DisabledMoveReturnsNoneAndNothingBlocks()
    {
        Floor();
        Box("Wall", new Vector3(2f, 1f, 0f), new Vector3(1f, 2f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.enabled = false;
        CollisionFlags flags = cc.Move(new Vector3(5f, 0f, 0f));
        Assert.Equal(CollisionFlags.None, flags);
        Assert.Equal(Vector3.zero, cc.transform.position - new Vector3(0f, 1f, 0f));
        Assert.False(cc.isGrounded);
    }

    [Fact]
    public void WorldShutdownWithLivingControllerAndUseAfterwardsWorks()
    {
        Floor();
        CharacterController cc = Make(new Vector3(0f, 3f, 0f));
        cc.Move(new Vector3(0f, -0.5f, 0f));
        PhysicsRuntime.Shutdown();
        // Mover released; next Move recreates it against the fresh world.
        CollisionFlags flags = cc.Move(new Vector3(0f, -2f, 0f));
        Assert.True((flags & CollisionFlags.Below) != 0 || cc.isGrounded, $"flags {flags}");
        Assert.True(cc.isGrounded, $"grounded {cc.isGrounded}");
    }

    [Fact]
    public void NoAllocationPerMoveAfterWarmUpWhenNoScriptListens()
    {
        Floor();
        Box("Wall", new Vector3(3f, 1f, 0f), new Vector3(1f, 2f, 4f));
        CharacterController cc = Make(new Vector3(0f, 1f, 0f));
        cc.Move(new Vector3(0f, -0.01f, 0f));
        // Warm up against the wall too: the first contact grows the listener buffer once.
        for (int i = 0; i < 60; i++)
            if ((cc.Move(new Vector3(0.1f, -0.01f, 0f)) & CollisionFlags.Sides) != 0) break;
        long allocated = Allocations.Steady(() =>
        {
        for (int i = 0; i < 200; i++)
            cc.Move(new Vector3(0.05f, -0.01f, 0f));
        });
        Assert.True(allocated == 0, $"allocated {allocated} bytes in 200 moves");
    }
}
