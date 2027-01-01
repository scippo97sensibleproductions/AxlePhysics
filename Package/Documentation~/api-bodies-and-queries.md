# Bodies and queries

This is part 1 of the AxlePhysics API reference: rigidbodies, colliders, materials, the static
`Physics` queries and `PhysicsScene`. Joints and contact callbacks are in
[`api-joints-and-contacts.md`](api-joints-and-contacts.md). The [guide](guide.md) explains how to set the
package up and use it; [`architecture.md`](architecture.md) describes how it is built.

Every type below is our own, in the namespace `AxlePhysics.Unity`, with Unity's names and members. A project
switches its scripts over with one file per assembly, for example
`global using Rigidbody = AxlePhysics.Unity.Rigidbody;`.

Each member has one of three statuses:

- **Works** — the member does what Unity's member of the same name does.
- **Partly** — it works, but not exactly as in Unity. The remark says what differs.
- **Stored only** — the value is kept so that code compiles and reads back what it wrote, but it has no
  effect on the simulation.

A member of Unity's that is missing from our type is not listed anywhere on this page. The types also have
a few members that Unity does not have; those are marked "Not in Unity" in their remark.

## What is partly there, and what is stored only

Readers usually look for these first. The tables below give the details.

**Partly works:**

- `Rigidbody.collisionDetectionMode` — `Continuous`, `ContinuousDynamic` and `ContinuousSpeculative` all
  turn on the same fast-moving flag; only `Discrete` is different.
- `Rigidbody.interpolation` — `Interpolate` and `Extrapolate` both track the body for publishing; only the
  prediction flag differs.
- `Rigidbody.maxLinearVelocity` — a non-finite value is applied to the body as 500.
- `Rigidbody.solverIterations` — 6 or fewer uses the engine default of 10 velocity steps.
- `Rigidbody.solverVelocityIterations` — 1 uses the engine default; higher values add position steps, up
  to a cap.
- `Rigidbody.sleepThreshold` — only 0 (never sleep) is honoured; any positive value keeps the one
  world-wide threshold.
- `Rigidbody.GetAccumulatedTorque(float)` — the step argument is ignored; the accumulated torque is not
  time-scaled.
- `Rigidbody.SweepTest` and `SweepTestAll` — only convex colliders are swept, and
  `SweepTestAll` returns at most 128 hits.
- `Collider.ClosestPoint` and `Physics.ClosestPoint` — for a concave collider they return the point itself
  and log an error.
- `Collider.Raycast` — the hit's `triangleIndex` is always -1, even on a non-convex mesh collider.
- `RaycastHit.textureCoord2` — falls back to the first channel when the mesh has no second channel.
- `Physics.ComputePenetration` — returns false when both colliders are concave.

**Stored only** (kept so code compiles; no effect):

- `Collider.contactOffset`, `Collider.providesContacts`
- `MeshCollider.cookingOptions`
- `Physics.ContactModifyEventCCD`
- `Physics.defaultContactOffset`, `Physics.sleepThreshold`, `Physics.defaultMaxDepenetrationVelocity`,
  `Physics.defaultMaxAngularSpeed`, `Physics.defaultSolverIterations`,
  `Physics.defaultSolverVelocityIterations`
- `Physics.BakeMesh` and `Physics.RebuildBroadphaseRegions` (both do nothing)
- `Physics.improvedPatchFriction`

## Rigidbody

Setup and state in `Rigidbody.cs`, forces and sweeps in `Rigidbody.Forces.cs`. Only dynamic and kinematic
bodies can be added; setting a force on a kinematic body does nothing.

| Member | Status | Remark |
|---|---|---|
| `linearVelocity`, `angularVelocity` | Works | Setting them on a kinematic body does nothing. A value set before the body exists is applied when the body is created. |
| `mass` | Works | |
| `useGravity` | Works | Turning gravity back on wakes the body. |
| `isKinematic` | Works | Becoming kinematic zeroes both velocities. Becoming dynamic wakes the body. |
| `linearDamping`, `angularDamping` | Works | A negative or non-finite value is applied to the body as 0. |
| `freezeRotation`, `constraints` | Works | The `FreezePosition` and `FreezeRotation` bits map to the body's frozen axes. |
| `collisionDetectionMode` | Partly | Every value except `Discrete` turns on the same fast-moving flag. |
| `includeLayers`, `excludeLayers` | Works | Added to the masks of every collider on the body. The collider's own `layerOverridePriority` applies to the combined masks. |
| `interpolation` | Partly | `Interpolate` and `Extrapolate` both track the body; only the prediction flag differs. |
| `automaticCenterOfMass`, `centerOfMass` | Works | Setting `centerOfMass` turns `automaticCenterOfMass` off. |
| `automaticInertiaTensor`, `inertiaTensor`, `inertiaTensorRotation` | Works | Setting either tensor property turns `automaticInertiaTensor` off. |
| `detectCollisions` | Works | Off means the body is built without colliders. |
| `position`, `rotation` | Works | Setting teleports the body. With no body yet, it moves the Transform. |
| `worldCenterOfMass` | Works | Computed from `position`, `rotation` and `centerOfMass`. |
| `maxAngularVelocity` | Works | A negative or non-finite value is applied to the body as 50. |
| `maxLinearVelocity` | Partly | A non-finite value is applied to the body as 500. |
| `maxDepenetrationVelocity` | Works | Limits below 10 m/s; 10 (the default) and above mean no limit. The smaller limit of two touching bodies counts. Small overlaps may leave slower than the limit. |
| `solverIterations` | Partly | 6 or fewer uses the engine default of 10 velocity steps; higher values are scaled up from it. |
| `solverVelocityIterations` | Partly | 1 uses the engine default; higher values add position steps, at most 20. |
| `sleepThreshold` | Partly | Only 0 (never sleep) is honoured. Any positive value keeps the one world-wide threshold. |
| `ResetCenterOfMass()` | Works | |
| `ResetInertiaTensor()` | Works | |
| `MovePosition()`, `MoveRotation()`, `Move()` | Works | The move is queued for the next step. A kinematic body is moved smoothly to the target; a dynamic body is teleported. |
| `Sleep()`, `WakeUp()`, `IsSleeping()` | Works | |
| `PublishTransform()` | Works | Copies the body pose to the Transform now, instead of waiting for the next step. |
| `GetPointVelocity()`, `GetRelativePointVelocity()` | Works | |
| `GetAccumulatedForce()` (both overloads) | Works | |
| `GetAccumulatedTorque()` (both overloads) | Partly | The `step` overload ignores its argument. |
| `AddForce()` (all overloads), `AddRelativeForce()` (all overloads), `AddTorque()` (all overloads), `AddRelativeTorque()` (all overloads), `AddForceAtPosition()` (both overloads) | Works | No effect on a kinematic body, or while no body exists. |
| `AddExplosionForce()` (all overloads) | Works | Strength falls linearly to 0 at the edge of the radius. The force is applied at the nearest point of the combined bounds. |
| `ClosestPointOnBounds()` | Works | Nearest point of the combined bounds of the enabled, non-trigger colliders. |
| `SweepTest()` (both overloads), `SweepTestAll()` (all overloads) | Partly | Sweeps each convex collider of this body. `SweepTestAll` returns at most 128 hits. |

## Collider

The base of all colliders. While enabled, a collider registers itself with the physics world.

| Member | Status | Remark |
|---|---|---|
| `isTrigger` | Works | |
| `material` | Works | Reading it first gives this collider its own copy of the shared material, or creates an empty one when there is none. |
| `sharedMaterial` | Works | Changing it updates the colliders that use it. |
| `attachedRigidbody` | Works | The body's Rigidbody while registered; otherwise the parent Rigidbody, if any. |
| `bounds` | Works | Empty bounds while the collider is not registered. |
| `contactOffset` | Stored only | |
| `hasModifiableContacts` | Works | |
| `providesContacts` | Stored only | |
| `includeLayers`, `excludeLayers`, `layerOverridePriority` | Works | Overrides the layer matrix for this collider. Excluded layers win over included ones; a layer neither mask mentions falls back to the matrix. When two overrides disagree, the higher priority wins; a tie answers "do not collide". `Rigidbody.includeLayers` and `Rigidbody.excludeLayers` add to every collider of the body; the collider's own `layerOverridePriority` applies to the combined masks. |
| `ClosestPoint(Vector3)` | Partly | Returns the point itself for a concave collider, or while the collider is not in the world. |
| `ClosestPointOnBounds(Vector3)` | Works | Nearest point of `bounds`. |
| `Raycast(Ray, out RaycastHit, float)` | Partly | The hit's `triangleIndex` is always -1, even on a non-convex mesh collider. |
| `GeometryHolder`, `GetGeometry<T>()` | Works | The collider's shape in world scale (`LowLevelPhysics`), for example `BoxGeometry`, `SphereGeometry` or `CapsuleGeometry`. `Invalid` for a collider with no shape. |

The primitive colliders below multiply their size, radius and centre by the Transform's world scale. A
non-finite value (or, for `CapsuleCollider`, a `direction` outside 0–2) builds no shape, so the collider
has no shape in the world until it is fixed.

When a Rigidbody carries a collider, a `GameObject` layer change is seen at the next step. On a still
collider without a Rigidbody it is swept up later: 512 slots are checked each step, going round, so with
more than 512 of them a change can take a few steps to arrive (`PoseSync.SyncLayers`).

## BoxCollider

| Member | Status | Remark |
|---|---|---|
| `center` | Works | |
| `size` | Works | Full size, not half extents. |

## SphereCollider

| Member | Status | Remark |
|---|---|---|
| `radius` | Works | Scaled by the largest component of the world scale. |
| `center` | Works | |

## CapsuleCollider

| Member | Status | Remark |
|---|---|---|
| `radius` | Works | Scaled by the larger of the two cross-axis scale components. |
| `height` | Works | Includes both end caps. Scaled along the capsule axis. |
| `direction` | Works | 0, 1 or 2 for X, Y or Z. |
| `center` | Works | |

## MeshCollider

| Member | Status | Remark |
|---|---|---|
| `sharedMesh` | Works | Cooking runs in the background by itself. |
| `convex` | Works | Off means a concave shape made of triangles. |
| `cookingOptions` | Stored only | Cooking does not read it. |

## TerrainCollider

Concave heights from the terrain data. The Transform's scale is ignored.

| Member | Status | Remark |
|---|---|---|
| `terrainData` | Works | Heightmap and hole changes rebuild the shape. |

## CharacterController

A capsule that moves its own Transform, sliding along contacts. It takes the collider members above.

| Member | Status | Remark |
|---|---|---|
| `height`, `radius`, `center` | Works | A capsule; `height` includes both end caps. |
| `slopeLimit`, `stepOffset`, `skinWidth`, `minMoveDistance` | Works | Used by `Move`. |
| `detectCollisions` | Works | Off means no shape is built. |
| `enableOverlapRecovery` | Works | |
| `isGrounded`, `collisionFlags`, `velocity` | Works | The result of the last `Move`. |
| `Move(Vector3)` | Works | Moves by the motion in world space. A disabled or inactive controller does nothing. `OnControllerColliderHit` messages are sent for hits. |
| `SimpleMove(Vector3)` | Works | Y ignored; gravity is added. Returns `isGrounded`. |

## WheelCollider

A suspension ray, a tyre and a spin. It has no solid shape.

| Member | Status | Remark |
|---|---|---|
| `center`, `radius`, `mass`, `wheelDampingRate`, `suspensionDistance`, `forceAppPointDistance` | Works | |
| `suspensionSpring`, `forwardFriction`, `sidewaysFriction` | Works | |
| `motorTorque`, `brakeTorque`, `steerAngle` | Works | Negative `brakeTorque` reads back as 0. |
| `suspensionExpansionLimited`, `sprungMass` | Works | Settable; the readout of the last step. |
| `isGrounded`, `rpm`, `rotationSpeed` | Works | The readout of the last step. |
| `GetGroundHit(out WheelHit)` | Works | False while not grounded. |
| `GetWorldPose(out Vector3, out Quaternion)` | Works | The tyre pose, rolled by the spin. |
| `ResetSprungMasses()`, `ConfigureVehicleSubsteps(float, int, int)` | Works | |

## PhysicsMaterial

Friction and bounce of a surface.

| Member | Status | Remark |
|---|---|---|
| `PhysicsMaterial()`, `PhysicsMaterial(string)` | Works | A name given to the constructor is applied when the material is enabled. |
| `PhysicsMaterial.Create(string)` | Works | Creates the material with `ScriptableObject.CreateInstance` and sets `name`. The name defaults to empty. |
| `dynamicFriction`, `staticFriction` | Works | Clamped to be non-negative; NaN becomes 0. |
| `bounciness` | Works | Clamped to 0–1; NaN becomes 0. |
| `frictionCombine`, `bounceCombine` | Works | An unknown value from a cast reads as `Average`. |

## ConstantForce

Applies a fixed force and torque to the object's Rigidbody. Requires a `Rigidbody` on the same object.

| Member | Status | Remark |
|---|---|---|
| `force`, `relativeForce`, `torque`, `relativeTorque` | Works | Applied every `FixedUpdate` as `ForceMode.Force`, when non-zero. |

## RaycastHit

The result of a ray or shape cast. Plain data: the collider is looked up by id, so the struct fits in a
`NativeArray`.

| Member | Status | Remark |
|---|---|---|
| `point`, `normal`, `distance` | Works | |
| `collider` | Works | Null when the collider is gone. |
| `colliderEntityId` | Works | The collider's entity id, readable from jobs. |
| `triangleIndex` | Works | -1 unless a non-convex mesh collider was hit. |
| `rigidbody` | Works | The hit body's Rigidbody, if any. |
| `transform` | Works | The body's Transform when the body has a Rigidbody, else the collider's. |
| `barycentricCoordinate` | Works | Reads the mesh on every call. `(1, 0, 0)` when there is no triangle. |
| `textureCoord` | Works | Interpolated over the hit triangle. Zero unless a non-convex mesh collider was hit. |
| `textureCoord2` | Partly | Falls back to the first channel when the mesh has no second channel. |
| `lightmapCoord` | Works | The second channel mapped by the hit collider's Renderer, when it has one; otherwise the second channel itself. |

## Physics

### Settings and world

| Member | Status | Remark |
|---|---|---|
| `IgnoreRaycastLayer`, `DefaultRaycastLayers`, `AllLayers` | Works | `IgnoreRaycastLayer` is 4. `DefaultRaycastLayers` is everything but that layer. `AllLayers` is all 32 layers. |
| `gravity` | Works | |
| `defaultPhysicsScene` | Works | The one physics world. See `PhysicsScene` below. |
| `simulationMode` | Works | `FixedUpdate` steps in `FixedUpdate`; `Update` steps in `Update`; `Script` steps only through `Simulate`. |
| `invokeCollisionCallbacks` | Works | Turning it off stops the collision and trigger messages. |
| `generateOnTriggerStayEvents` | Works | Off means no `OnTriggerStay` messages. |
| `reuseCollisionCallbacks` | Works | On means one shared `Collision` object is filled again for every handler. |
| `queriesHitTriggers` | Works | The default for queries that pass `QueryTriggerInteraction.UseGlobal`. |
| `queriesHitBackfaces` | Works | |
| `ContactEvent` | Works | Sent once per step, after poses are written and before the collision messages. The data is valid inside the handler only. |
| `ContactModifyEvent` | Works | Subscribed through `ContactModification`; see [`api-joints-and-contacts.md`](api-joints-and-contacts.md). |
| `ContactModifyEventCCD` | Stored only | Fast-body contacts arrive in `ContactModifyEvent` instead. |
| `defaultContactOffset`, `sleepThreshold`, `defaultMaxDepenetrationVelocity`, `defaultMaxAngularSpeed`, `defaultSolverIterations`, `defaultSolverVelocityIterations` | Stored only | Read back what you wrote. No effect on new bodies or colliders. |
| `improvedPatchFriction` | Stored only | A PhysX friction choice with no effect. |
| `bounceThreshold` | Works | |
| `IgnoreLayerCollision()`, `GetIgnoreLayerCollision()` | Works | A change also ends contacts that already exist. |
| `IgnoreCollision()`, `GetIgnoreCollision()` | Works | Ignoring a pair also ends contacts that already exist. |
| `Simulate(float)` | Works | Only in `Script` mode; logs an error otherwise. A step of 0 or less does nothing. |
| `SyncTransforms()` | Works | |
| `BakeMesh()` (both overloads) | Stored only | Does nothing. Cooking runs in the background by itself. |
| `RebuildBroadphaseRegions()` | Stored only | Does nothing. |

### Casts

All cast functions reject a zero or non-finite direction and a `maxDistance` of 0 or less (no hit).

| Member | Status | Remark |
|---|---|---|
| `Raycast()` (all overloads) | Works | |
| `Linecast()` (all overloads) | Works | |
| `CapsuleCast()` (all overloads) | Works | |
| `SphereCast()` (all overloads) | Works | |
| `BoxCast()` (all overloads) | Works | |
| `RaycastAll()` (all overloads) | Works | |
| `RaycastNonAlloc()` (all overloads) | Works | |
| `CapsuleCastAll()`, `SphereCastAll()` (all overloads), `BoxCastAll()` | Works | |
| `CapsuleCastNonAlloc()`, `SphereCastNonAlloc()` (all overloads), `BoxCastNonAlloc()` | Works | |

### Overlaps and checks

| Member | Status | Remark |
|---|---|---|
| `OverlapSphere()` (both forms), `OverlapCapsule()` (both forms), `OverlapBox()` (both forms) | Works | `layerMask` defaults to all layers. The NonAlloc forms fill the array you pass and return the count. |
| `CheckSphere()`, `CheckCapsule()`, `CheckBox()` | Works | |

### Colliders at given poses

These work on shapes without the world, at the poses you pass.

| Member | Status | Remark |
|---|---|---|
| `ComputePenetration()` | Partly | Returns false when both colliders are concave. |
| `ComputeSweep()` | Works | Not in Unity: moves a convex collider along a direction until it touches another one. Distance 0 means they touch or overlap at the start. |
| `ClosestPoint(point, collider, position, rotation)` | Partly | Returns the point itself for a concave collider. |

### Batched queries

Each command struct holds one query. `ScheduleBatch` runs the whole batch before it returns, on our own
worker threads, and returns a completed handle; results are readable at once. Batches run one at a time,
from the main thread. The result array must hold `commands * maxHits` entries. One result slot is filled
per hit, in order, with one default entry after the last hit of each command. A zero or non-finite direction
or a distance of 0 or less gives no hit.

| Member | Status | Remark |
|---|---|---|
| `QueryParameters`, `QueryParameters.Default` | Works | `layerMask`, `hitMultipleFaces`, `hitTriggers` and `hitBackfaces`. With `maxHits` above 1, `hitMultipleFaces` makes every crossed face its own hit. |
| `RaycastCommand`, `SpherecastCommand`, `BoxcastCommand`, `CapsulecastCommand` | Works | Fields for the cast, with and without an explicit `PhysicsScene`. `ScheduleBatch(commands, results, minCommandsPerJob, maxHits = 1, dependsOn = default)`. |
| `OverlapSphereCommand`, `OverlapCapsuleCommand`, `OverlapBoxCommand` | Works | Fields for the overlap. `ScheduleBatch(commands, results, minCommandsPerJob, maxHits, dependsOn = default)`; results are `ColliderHit`. |
| `ColliderHit` | Works | `collider` and `entityId`, looked up by id. Null collider when gone. |
| `ClosestPointCommand` | Partly | The `scale` field is stored and not applied; the collider's own scale from its Transform is used. A null, unknown or concave collider gives the input point back. `ScheduleBatch(commands, results, minCommandsPerJob, dependsOn = default)`; results are the closest points. |

## PhysicsScene

Unity's per-scene query object. There is one physics world, so every scene returns the same one, and every
method delegates to `Physics`.

| Member | Status | Remark |
|---|---|---|
| `IsValid()` | Works | True for `Physics.defaultPhysicsScene`. |
| `Simulate(float)` | Works | Delegates to `Physics.Simulate`. |
| `RunSimulationStages(float, SimulationStage, SimulationOption)` | Works | Only in `Script` mode; logs an error otherwise. Joint breaks, contact events and messages come with `PublishSimulationResults`, once per step. |
| `SimulationStage`, `SimulationOption` | Works | The stage and option values for `RunSimulationStages`. |
| `IsEmpty()` | Works | |
| `InterpolateBodies()`, `ResetInterpolationPoses()` | Works | Log an error, as Unity does for the default scene, which is the only one here. |
| `ReleaseLastSimulationStepBuffers()` | Stored only | Does nothing. The buffers are used again by the next step. |
| `Raycast()` (all overloads), `SphereCast()` (all overloads), `CapsuleCast()` (all overloads), `BoxCast()` (all overloads) | Works | Delegate to `Physics`. |
| `OverlapSphere(results)`, `OverlapCapsule(results)`, `OverlapBox(results)` | Works | The NonAlloc forms. Here `OverlapBox` defaults to `DefaultRaycastLayers`. |
| `Equals`, `GetHashCode`, `==`, `!=` | Works | Compare the valid flag only. |
| `GetPhysicsScene()` (extension method on `Scene`) | Works | Returns `defaultPhysicsScene` for every scene. |
| `PhysicsSceneLoadScope(PhysicsScene)` | Stored only | Does nothing. There is one physics scene, so loading goes to it either way. |

## Enums

Same names and values as Unity's enums, so serialized numbers and casts keep working.

| Member | Status | Remark |
|---|---|---|
| `ForceMode` | Works | |
| `RigidbodyInterpolation` | Works | |
| `CollisionDetectionMode` | Works | All non-`Discrete` values turn on the same fast-moving flag. See `Rigidbody.collisionDetectionMode`. |
| `QueryTriggerInteraction` | Works | |
| `PhysicsMaterialCombine` | Works | |
| `SimulationMode` | Works | |
| `RigidbodyConstraints` | Works | |
| `MeshColliderCookingOptions` | Works | The values are stored; they do not change cooking. See `MeshCollider.cookingOptions`. |
