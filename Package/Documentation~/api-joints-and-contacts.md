# Joints, contacts and messages

Joints, `Collision` and `ContactPoint`, the messages they send, the contact events and
contact modification, immediate contact generation, and the batched query commands. All
types here are in `AxlePhysics.Unity`, except `ImmediatePhysics` and its helpers, which
are in `AxlePhysics.Unity.LowLevelPhysics`. For bodies and queries, see
[api-bodies-and-queries.md](api-bodies-and-queries.md). For the engine layout, see
[architecture.md](architecture.md).

This page lists the members present on our types. A member of Unity's that is missing from
our type is not listed.

Every member is marked **Works**, **Partly** or **Stored only**:

- **Works**: the value is read by the engine and changes the simulation as Unity's does.
- **Partly**: it works, but differs from Unity's in what the remark says.
- **Stored only**: the value is kept (so scenes and code that set it still compile and read
  back), but nothing uses it. It has no effect.

A joint whose connected body is destroyed ends; it does not grab the world instead. This
counts as Partly behaviour for every joint.

## Partly or stored only, first

Read these before using the rest:

**Joint (all joints)**

- `currentForce`, `currentTorque` — Partly. The engine reports one magnitude for all three
  axes, so the value sits on X and Y and Z are zero, with no sign. A locked axis reports its
  holding force too, not only limits and drives.
- `enablePreprocessing`, `massScale`, `connectedMassScale` — Stored only.
- `autoConfigureConnectedOrientation` and `connectedOrientation` work on `Joint`. Setting
  `connectedOrientation` while auto-configuration is on has no effect.
- A joint whose connected body is destroyed ends. It does not grab the world instead.

**SpringJoint**

- `tolerance` — Stored only.
- With `spring` at 0, `maxDistance` is not used. The upper end of the range is open.

**ConstantForce**

- `force`, `relativeForce`, `torque`, `relativeTorque` — Works. Each is applied every step
  as a force, not an impulse.

**ConfigurableJoint**

- `projectionMode`, `projectionDistance`, `projectionAngle`, `swapBodies` — Stored only.
- `configuredInWorldSpace` — Stored only, and ignored: targets and limits always mean the
  connected body's frame seen from this object's frame.
- `angularXLimitSpring`, `angularYZLimitSpring` — Stored only. Limits are hard.
- `bounciness` and `contactDistance` on every limit — Stored only.
- `JointDrive.useAcceleration` — Partly: the drive values are multiplied by the own body's
  mass when it is on. There is no per-axis mass.
- `rotationDriveMode` — Partly. With `Slerp`, all three angular drives use `slerpDrive`.
  With `XYAndZ`, `angularYMotion` and `angularZMotion` still share
  `angularYZDrive`, and both swing limits are symmetric.
- `JointDrive` without stiffness: a motor is a position drive (spring plus damper). A pure
  damper becomes a spring too weak to notice (damper x 0.001), not a velocity drive.

**HingeJoint**

- `extendedLimits` — Stored only.
- `JointMotor.freeSpin` — Stored only. A motor with `freeSpin` still brakes; it never goes
  to zero force.
- `JointLimits.bounciness`, `bounceMinVelocity`, `contactDistance` — Stored only.
- `useAcceleration` — Partly: the motor force (or spring and damper) is multiplied by the
  own body's mass when it is on.
- Twist limits are clamped to -177..177 degrees.
- Only one drive at a time: a motor wins over a spring (`useMotor` first, else
  `useSpring`).
- `angle` is 0 while the joint's frames are not ready (for example before the first
  simulated step creates the constraint).

**CharacterJoint**

- `twistLimitSpring`, `swingLimitSpring` — Stored only.
- `enableProjection`, `projectionDistance`, `projectionAngle` — Stored only.
- `bounciness` and `contactDistance` on the limits — Stored only.
- Swing limits are symmetric: `swing1Limit` bounds Y both ways, `swing2Limit` bounds Z
  both ways. A negative limit is read as its absolute value.

**FixedJoint** has no members of its own.

**Collision**

- `impulse` — Partly. Jolt does not report the solver push, so this is an estimate from
  approach speed and masses. It scales with the step length, and on `OnCollisionExit`, and
  when no contact record was kept, it is zero. See [`Collision`](#collision).
- `contacts` on exit is an empty array; `contactCount` is 0 there.
- A `Collision` is reused between callbacks when `Physics.reuseCollisionCallbacks` is on.
  Reading it later gives the latest collision filled into it.
- At most 4 contact points are reported per pair.
- If the colliders under a contact that goes on change, the old pair ends with an exit and
  the new pair starts with an enter.

**Contact events and contact modification**

- `Physics.ContactEvent` sends non-sensor pairs only. A collider is included when
  `providesContacts` is on, or when a script on a receiving side handles the phase.
- `Physics.ContactModifyEventCCD` never fires. Fast-body contacts arrive in
  `Physics.ContactModifyEvent`.
- At most four contact points can be edited. `GetFaceIndex` always returns `0xFFFFFFFF`.

**Batched queries**

- `ScheduleBatch` does the whole batch before it returns and returns a completed handle.
  Results are readable at once. The work runs on this package's own worker threads, not
  Unity's job system.
- The `physicsScene` fields on the commands are stored only. Batched queries always run
  against the default world.
- `ClosestPointCommand.scale` is stored only. The collider's own scale from its Transform
  is used, as `Physics.ClosestPoint` does.
- `QueryParameters.hitMultipleFaces` is honoured by batched rays only (not by sphere,
  box or capsule casts).

## Joint

Base class of every joint. A constraint between this object's `Rigidbody` and
`connectedBody`, or the world when that is null. Targets and limits describe the connected
body's frame seen from this object's frame. `anchor`, `connectedAnchor` and `axis` are in
this object's own space.

On enable, a joint adds a `Rigidbody` to its GameObject if none is there, as Unity does.
Changing `anchor`, `axis`, `secondaryAxis`, `connectedBody`, `connectedAnchor`,
`autoConfigureConnectedAnchor`, `autoConfigureConnectedOrientation` or
`connectedOrientation` rebuilds the frames on the next step. Changing limits,
drives or `enableCollision` rebuilds the constraint with the same frames.

| Member | Status | Remark |
| --- | --- | --- |
| `connectedBody` | Works | When this is set and the body is later destroyed, the joint ends; it does not grab the world instead. |
| `anchor` | Works | Scaled by the Transform's lossy scale. |
| `axis` | Works | The joint's X axis in own space. |
| `autoConfigureConnectedAnchor` | Works | When on, `connectedAnchor` is recomputed from `anchor` whenever the frames rebuild. |
| `connectedAnchor` | Works | Scaled by the connected body's lossy scale. |
| `autoConfigureConnectedOrientation` | Works | When on, `connectedOrientation` is taken from the bodies' relative rotation whenever the joint is made or enabled. Default on. |
| `connectedOrientation` | Works | The joint frame's rotation in the connected body's space, or in the world without one. Setting it while `autoConfigureConnectedOrientation` is on has no effect. |
| `breakForce` | Partly | Checked once per step, after the step. Sending `OnJointBreak` and destroying the joint then. `+Infinity` never breaks. |
| `breakTorque` | Partly | As `breakForce`, against the torque magnitude. When both are exceeded, the force is the value sent. |
| `enableCollision` | Works | When off, the two bodies do not collide with each other. |
| `enablePreprocessing` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `massScale` | Stored only | Kept so scenes and code compile; nothing reads it. Mass effects of drives use the own body's mass (`useAcceleration`). |
| `connectedMassScale` | Stored only | As `massScale`. |
| `currentForce` | Partly | One magnitude on X; Y and Z are always zero, signs lost. Zero with no constraint or no world. |
| `currentTorque` | Partly | As `currentForce`, for the torque. |

## ConfigurableJoint

Per-axis motion, limits and drives. Angles in limits are in degrees. See the summary at
the top for what differs from Unity's.

| Member | Status | Remark |
| --- | --- | --- |
| `secondaryAxis` | Works | Defines the frame with `axis`: X is `axis`, Z is their cross product, Y follows. Changing it rebuilds the frames. |
| `xMotion`, `yMotion`, `zMotion` | Works | `Free`, `Limited` or `Locked` per linear axis. |
| `angularXMotion` | Works | Twist about X. |
| `angularYMotion`, `angularZMotion` | Works | Swing about Y and Z. |
| `linearLimit` | Partly | `limit` is used, symmetric about 0 on each limited linear axis. `bounciness` and `contactDistance` are stored only. |
| `lowAngularXLimit`, `highAngularXLimit` | Partly | `limit` is the twist range in degrees. `bounciness` and `contactDistance` are stored only. |
| `angularYLimit`, `angularZLimit` | Partly | `limit`, symmetric about 0 (degrees). `bounciness` and `contactDistance` stored only. |
| `linearLimitSpring` | Works | Spring and damper of the linear limit. Shared by all three linear axes. |
| `angularXLimitSpring` | Stored only | Kept so scenes and code compile; limits are hard. Setting it does not even mark the joint dirty. |
| `angularYZLimitSpring` | Stored only | As `angularXLimitSpring`. |
| `targetPosition` | Works | Linear drive target, in joint frame space. Changing it only retargets, on the next step. |
| `targetVelocity` | Works | Linear velocity target. |
| `targetRotation` | Works | Rotation target. A default (unset) quaternion is read as identity. |
| `targetAngularVelocity` | Works | Angular velocity target. |
| `xDrive`, `yDrive`, `zDrive` | Works | Per-axis drives. See `JointDrive`. |
| `angularXDrive` | Works | Twist drive. With `rotationDriveMode` set to `Slerp`, `slerpDrive` is used instead. |
| `angularYZDrive` | Works | Shared drive for swing Y and swing Z. With `Slerp`, `slerpDrive` is used instead. |
| `slerpDrive` | Partly | Used for all three angular axes when `rotationDriveMode` is `Slerp`. |
| `rotationDriveMode` | Partly | `Slerp`: all angular axes use `slerpDrive`. `XYAndZ`: twist uses `angularXDrive`, swing uses `angularYZDrive`. |
| `projectionMode` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `projectionDistance` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `projectionAngle` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `configuredInWorldSpace` | Stored only | Ignored. Targets and limits are always read in the connected body's frame seen from this object's frame. |
| `swapBodies` | Stored only | Kept so scenes and code compile; nothing reads it. |

### JointDrive

A position or velocity motor. Our drives are position drives, so a pure damper differs
(see `maximumForce`, `positionDamper`). Default: no spring, unlimited `maximumForce`, so
setting only a spring works.

| Member | Status | Remark |
| --- | --- | --- |
| `positionSpring` | Works | Spring stiffness. Values up to 0 with a damper over 0 take the damper rule below. |
| `positionDamper` | Partly | With a spring, the damper works. Damper alone becomes a spring too weak to notice (damper x 0.001). |
| `maximumForce` | Works | The Jolt drive's maximum force. |
| `useAcceleration` | Partly | When on, spring and damper are multiplied by the own body's mass (not `maximumForce`). |

### SoftJointLimit

A soft limit on one axis.

| Member | Status | Remark |
| --- | --- | --- |
| `limit` | Works | Degrees for angular limits, world units for `linearLimit`. |
| `bounciness` | Stored only | Kept so scenes compile; nothing reads it. |
| `contactDistance` | Stored only | Kept so scenes compile; nothing reads it. |

### SoftJointLimitSpring

Spring of a soft limit.

| Member | Status | Remark |
| --- | --- | --- |
| `spring` | Partly | Works for `linearLimitSpring` only. On the angular limit springs it is stored only. |
| `damper` | Partly | As `spring`. |

## FixedJoint

Every axis locked. Its drive target is the frames as created, so it holds the relative
pose the joint was created with.

| Member | Status | Remark |
| --- | --- | --- |
| (no members of its own) | Works | Inherits every `Joint` member (`connectedBody`, `anchor`, break forces, `currentForce`, and so on). |

## SpringJoint

A distance constraint between the anchors. Between `minDistance` and `maxDistance` beyond
the distance the anchors were apart when the frames were computed, the distance is held
by a spring. With `spring` at 0, `maxDistance` is not used and the range is open above.

| Member | Status | Remark |
| --- | --- | --- |
| `spring` | Works | Stiffness. Default 10. |
| `damper` | Works | Damping of the spring. Default 0.2. |
| `minDistance` | Works | Added to the rest distance for the near end of the range. |
| `maxDistance` | Partly | Added to the rest distance for the far end, only when `spring` is over 0. At 0 the far end is open. |
| `tolerance` | Stored only | Kept so scenes and code compile; nothing reads it. Default 0.025. |

## ConstantForce

A force and torque applied to this object's `Rigidbody` every step. It requires a
`Rigidbody` on the same GameObject. The values are forces, not impulses.

| Member | Status | Remark |
| --- | --- | --- |
| `force` | Works | World-space force, applied each step. |
| `relativeForce` | Works | Force in own space, applied each step. |
| `torque` | Works | World-space torque, applied each step. |
| `relativeTorque` | Works | Torque in own space, applied each step. |

## HingeJoint

Every axis locked but twist about `Joint.axis`. Twist limits, motor speed and spring
target are negated internally, so a positive Unity angle is this body turning by +angle
about the axis from the connected body.

| Member | Status | Remark |
| --- | --- | --- |
| `useSpring` | Works | Selects the spring drive when no motor is on. |
| `spring` | Works | The spring that pulls the twist towards `targetPosition`. See `JointSpring`. |
| `useMotor` | Works | Selects the motor drive. Wins over `useSpring`. |
| `motor` | Works | See `JointMotor`. |
| `useLimits` | Works | When on, the twist is limited to `limits.min..limits.max` (degrees). When off, the twist is free. |
| `limits` | Partly | `min` and `max`, clamped to -177..177 degrees. `bounciness`, `bounceMinVelocity` and `contactDistance` stored only. |
| `extendedLimits` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `useAcceleration` | Partly | When on, the motor force (or the spring and damper) is multiplied by the own body's mass. |
| `angle` | Partly | Own body turned about the axis relative to the connected one, degrees. 0 until the frames exist. |
| `velocity` | Works | Own angular velocity minus the connected one's, along the world axis, degrees per second. 0 without an own body. |

### JointMotor

A hinge motor.

| Member | Status | Remark |
| --- | --- | --- |
| `targetVelocity` | Works | Degrees per second, negated internally. |
| `force` | Works | Maximum motor force, scaled by mass when `useAcceleration` is on. |
| `freeSpin` | Stored only | Kept so scenes and code compile. The motor still brakes; it never goes to zero force. |

### JointLimits

Hinge twist limits.

| Member | Status | Remark |
| --- | --- | --- |
| `min`, `max` | Partly | Used when `useLimits` is on, clamped to -177..177 degrees. |
| `bounciness` | Stored only | Kept so scenes compile; nothing reads it. |
| `bounceMinVelocity` | Stored only | Kept so scenes compile; nothing reads it. |
| `contactDistance` | Stored only | Kept so scenes compile; nothing reads it. |

### JointSpring

Hinge spring towards `targetPosition`, as public fields (as Unity exposes them).

| Member | Status | Remark |
| --- | --- | --- |
| `spring` | Works | Stiffness. Damper alone becomes a spring too weak to notice (damper x 0.001). |
| `damper` | Works | Damper. Scaled by mass when `useAcceleration` is on. |
| `targetPosition` | Works | Angle the spring pulls towards, degrees, negated internally. |

## CharacterJoint

Linear locked, twist limited low..high, swing limited on Y and Z. Limits are hard and
always correct drift; there is no projection and no limit spring.

| Member | Status | Remark |
| --- | --- | --- |
| `swingAxis` | Works | The secondary axis (`Joint.axis` is X). Changing it rebuilds the frames. |
| `lowTwistLimit`, `highTwistLimit` | Partly | `limit` is the twist range in degrees. Defaults: low -20, high 70. |
| `swing1Limit` | Partly | Bounds swing about Y both ways (degrees; default 40). A negative value is read as absolute. |
| `swing2Limit` | Partly | Bounds swing about Z both ways (degrees; default 40). A negative value is read as absolute. |
| `twistLimitSpring` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `swingLimitSpring` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `enableProjection` | Stored only | Kept so scenes and code compile; nothing reads it. |
| `projectionDistance` | Stored only | Kept so scenes and code compile; nothing reads it. Default 0.1. |
| `projectionAngle` | Stored only | Kept so scenes and code compile; nothing reads it. Default 180. |

## TerrainCollider

A terrain collider: heights and holes come from Unity's `TerrainData`. It ignores its
Transform's scale. Synced heightmap or holes changes rebuild the shape.

| Member | Status | Remark |
| --- | --- | --- |
| `terrainData` | Works | Setting it rebuilds the shape. Null gives no shape. |

## PhysicsTerrain

GameObject creation for terrains, with our collider instead of Unity's built-in physics
one.

| Member | Status | Remark |
| --- | --- | --- |
| `Create(TerrainData)` | Works | Creates the terrain GameObject, strips components but `Transform` and `Terrain`, adds our collider. |

## Collision

Describes a collision to the script that receives it. One instance is filled for one
receiver per callback. When `Physics.reuseCollisionCallbacks` is on (the default), the
same instance is reused for every callback whose code path is the collision path and
across steps: do not store it. When it is off, a fresh instance is created per receiver.

The `this*` members describe the receiving side, the others the other side. (The receiver
is "this" side; the other collider is the one the message was sent about.)

If the colliders under a contact that goes on change, the old pair ends with an exit and
the new pair starts with an enter. There is no stay for the change itself.

| Member | Status | Remark |
| --- | --- | --- |
| `impulse` | Partly | Push along the normal, summed over contacts. An estimate from approach speed and masses; zero on exit. |
| `relativeVelocity` | Works | Other minus this velocity, at the moment of collision. On exit, the current difference. |
| `thisLinearVelocity` | Works | Velocity of this side's `Rigidbody` at the moment of collision; zero without one. |
| `linearVelocity` | Works | Velocity of the other `Rigidbody` at the moment of collision; zero without one. |
| `thisAngularVelocity` | Works | Angular velocity of this side's `Rigidbody` at the moment of collision; zero without one. |
| `angularVelocity` | Works | Angular velocity of the other `Rigidbody` at the moment of collision; zero without one. |
| `thisRigidbody` | Works | The receiving side's `Rigidbody`, or null without one. |
| `rigidbody` | Works | The other side's `Rigidbody`, or null without one. |
| `thisBody` | Works | `thisRigidbody` as a `Component`; null without a `Rigidbody`. |
| `body` | Works | The other side's `Rigidbody` as a `Component`; null without one. |
| `thisCollider` | Works | The collider receiving the message. |
| `collider` | Works | The collider that was hit. |
| `thisTransform` | Works | The receiving side's `Rigidbody` transform if it has one, else its collider's transform. |
| `transform` | Works | The other side's `Rigidbody` transform if it has one, else its collider's transform. |
| `thisGameObject` | Works | The GameObject of `thisTransform`. |
| `gameObject` | Works | The GameObject of `transform`. |
| `contactCount` | Partly | Number of contact points, at most 4. Zero on exit. |
| `contacts` | Works | A copy of the contact points (allocates); exit gives an empty array. Prefer `GetContact` or `GetContacts`. |
| `GetContact(int)` | Works | Returns contact `index`; throws `ArgumentOutOfRangeException` outside `[0, contactCount)`. |
| `GetContacts(ContactPoint[])` | Works | Copies contacts into the array, returns how many were copied. Throws `ArgumentNullException` on null. |
| `GetContacts(List<ContactPoint>)` | Works | Clears the list, copies contacts into it, returns the count. Throws `ArgumentNullException` on null. |

## ContactPoint

One point where two colliders touch. The normal points from the other collider to this
one. At most 4 per pair are reported.

| Member | Status | Remark |
| --- | --- | --- |
| `point` | Works | World point of contact. |
| `normal` | Works | From the other collider to this one (flipped for the other receiver). |
| `impulse` | Partly | This contact's share of `Collision.impulse`, split equally. Same estimate and zeros. |
| `separation` | Works | The engine's separation at the point. |
| `thisCollider` | Works | The receiving side's collider. |
| `otherCollider` | Works | The other side's collider. |

## Physics.ContactEvent

`Physics.ContactEvent` is sent during publish, after the step and after poses are written
back. It carries one header per body pair. Sensor pairs are not sent. A collider pair is
included when `providesContacts` is on for either collider, or when a script on a side
handles the phase. A stay is included only when all phases are wanted for that side.
Handlers are called one by one. An exception in a handler is logged, not rethrown.

### ContactPairHeader

All contact pairs between two bodies for a step. Valid until the next step. Body lookups
are main thread only.

| Member | Status | Remark |
| --- | --- | --- |
| `bodyEntityId`, `otherBodyEntityId` | Works | Entity ids of the two bodies. |
| `body`, `otherBody` | Works | The first and second body's `Rigidbody` as a `Component`, or null without one. Main thread only. |
| `bodyLinearVelocity`, `bodyAngularVelocity` | Works | Velocities of the first body. |
| `otherBodyLinearVelocity`, `otherBodyAngularVelocity` | Works | Velocities of the second body. |
| `pairCount` | Works | Number of collider pairs under this header. |
| `GetContactPair(int)` | Works | Returns pair `index`; throws `ArgumentOutOfRangeException` outside `[0, pairCount)`. |

### ContactPair

One collider pair's contacts for a step. Valid until the next step. Collider lookups are
main thread only.

| Member | Status | Remark |
| --- | --- | --- |
| `colliderEntityId`, `otherColliderEntityId` | Works | Entity ids of the two colliders. |
| `collider`, `otherCollider` | Works | The first and second collider, or null when it no longer exists. Main thread only. |
| `contactCount` | Works | Number of contact points, at most 4. Zero on exit. |
| `impulseSum` | Works | Push summed over the contacts. Same estimate as `Collision.impulse`. |
| `isCollisionEnter`, `isCollisionStay`, `isCollisionExit` | Works | Phase flags for this pair. |
| `GetContactPoint(int)` | Works | Returns contact `index`; throws `ArgumentOutOfRangeException` outside `[0, contactCount)`. |
| `GetContactPointFaceIndex(int)` | Partly | Face index of the pair's mesh contact, or `0xFFFFFFFF` when unknown or the index is out of range. |
| `CopyToNativeArray(NativeArray<ContactPairPoint>)` | Works | Copies the contact points into the array. |

### ContactPairPoint

One contact point of a `ContactPair`. The normal points from the other collider to this
pair's first collider.

| Member | Status | Remark |
| --- | --- | --- |
| `position` | Works | World point of contact. |
| `separation` | Works | The engine's separation at the point. |
| `normal` | Works | From the other collider to this pair's first collider. |
| `impulse` | Works | This contact's share of `impulseSum`, split equally. |

## Physics.ContactModifyEvent and Physics.ContactModifyEventCCD

`Physics.ContactModifyEvent` is called during the step, from worker threads, once per
contact pair. The `PhysicsScene` passed is always the default scene. Read and write
plain values only during the call.

`Physics.ContactModifyEventCCD` never fires. Fast-body contacts arrive in
`Physics.ContactModifyEvent`.

### ModifiableContactPair

One contact pair during `Physics.ContactModifyEvent`. Valid only during that call.
Normal, friction, bounciness, target velocity and masses are shared by the whole pair,
not per point. At most four contact points can be edited.

| Member | Status | Remark |
| --- | --- | --- |
| `colliderEntityId`, `otherColliderEntityId` | Works | Entity ids of the two colliders, or default when none is stored. |
| `bodyEntityId`, `otherBodyEntityId` | Works | Entity ids of the two bodies, or default when none is stored. |
| `position`, `rotation` | Works | World pose of this collider: the body pose with the collider's local pose applied. |
| `otherPosition`, `otherRotation` | Works | World pose of the other collider. |
| `bodyVelocity`, `bodyAngularVelocity` | Works | Velocities of this body. |
| `otherBodyVelocity`, `otherBodyAngularVelocity` | Works | Velocities of the other body. |
| `contactCount` | Works | Number of editable contact points, at most 4. |
| `massProperties` | Works | Inverse mass and inertia scales of both bodies. Shared by the whole pair. |
| `GetPoint(int)`, `SetPoint(int, Vector3)` | Works | World point of contact `i`. |
| `GetNormal(int)`, `SetNormal(int, Vector3)` | Works | Normal of the pair. Shared by the whole pair. |
| `GetSeparation(int)`, `SetSeparation(int, float)` | Works | Separation at point `i`. |
| `GetTargetVelocity(int)`, `SetTargetVelocity(int, Vector3)` | Works | Wanted velocity of this body relative to the other along the surface. Shared by the whole pair. |
| `GetBounciness(int)`, `SetBounciness(int, float)` | Works | Combined bounciness of the pair. Shared by the whole pair. |
| `GetStaticFriction(int)`, `SetStaticFriction(int, float)` | Works | Combined friction of the pair. Shared by the whole pair. |
| `GetDynamicFriction(int)`, `SetDynamicFriction(int, float)` | Works | Same combined friction value as the static friction. Shared by the whole pair. |
| `GetMaxImpulse(int)` | Partly | `float.MaxValue` for a live contact, 0 for an ignored one. |
| `SetMaxImpulse(int, float)` | Partly | A value at or under 0 ignores the contact. A positive value does nothing. |
| `GetFaceIndex(int)` | Stored only | Always returns `0xFFFFFFFF`. |
| `IgnoreContact(int)` | Works | Ignores contact `i` by pushing its separation to 10. |

### ModifiableMassProperties

Scales of the two bodies' inverse masses and inertias for one contact pair.

| Member | Status | Remark |
| --- | --- | --- |
| `inverseMassScale`, `inverseInertiaScale` | Works | Scales for this body. |
| `otherInverseMassScale`, `otherInverseInertiaScale` | Works | Scales for the other body. |

## ImmediatePhysics

In `AxlePhysics.Unity.LowLevelPhysics`. Contacts between geometry pairs outside any
world. No world is needed. Shapes are made and released inside the call.

### ImmediateTransform

| Member | Status | Remark |
| --- | --- | --- |
| `Position`, `Rotation` | Works | Pose of the geometry. |
| Constructor `(Vector3, Quaternion)` | Works | Sets pose from position and rotation. |

### ImmediateContact

| Member | Status | Remark |
| --- | --- | --- |
| `Normal`, `Point`, `Separation` | Works | Normal, world point and separation of one generated contact. |
| Constructor `(Vector3, Vector3, float)` | Works | Sets normal, point and separation. Argument order is normal, point, separation. |

### ImmediatePhysics.GenerateContacts

| Member | Status | Remark |
| --- | --- | --- |
| `GenerateContacts(geom1, geom2, xform1, xform2, pairCount, outContacts, outContactCounts, contactDistance)` | Works | Contacts of every pair are stored one after another in `outContacts`. `outContactCounts` gets how many each pair wrote. Returns the total written. `contactDistance` defaults to 0.01. Writes stop when `outContacts` is full. A pair with an unresolved geometry writes 0. |

Geometry input is `GeometryHolder` values from `GeometryHolder.Create`. A mesh or
terrain geometry resolves its shape from its collider entity. An invalid or unknown
geometry writes no contacts for that pair.

## QueryParameters

Parameters shared by the batched query commands.

| Member | Status | Remark |
| --- | --- | --- |
| `layerMask` | Works | Bit mask, cast to `uint` for the engine. |
| `hitMultipleFaces` | Partly | Honoured by batched rays only (maxHits over 1): every crossed face is its own hit. Ignored by the other commands. |
| `hitTriggers` | Works | `Ignore` never hits sensors, `Collide` always does, `UseGlobal` follows `Physics.queriesHitTriggers`. |
| `hitBackfaces` | Works | Passed to the engine query filter. |
| Constructor `(layerMask, hitMultipleFaces, hitTriggers, hitBackfaces)` | Works | Defaults: `DefaultRaycastLayers`, false, `UseGlobal`, false. |
| `Default` | Works | `QueryParameters(Physics.DefaultRaycastLayers, false, UseGlobal, false)`. |

## ColliderHit

Plain-data result of a batched overlap query. The collider is looked up by id.

| Member | Status | Remark |
| --- | --- | --- |
| `entityId` | Works | The hit collider's `EntityId`, or default when none was written. |
| `collider` | Works | The collider for the stored id, looked up on read; null for a default/empty slot. |

## Batched query commands

The batched casts and overlaps (`BatchQueries.cs` and `BatchQueries.Shapes.cs`).

All `ScheduleBatch` overloads run the whole batch before returning and return a completed
`JobHandle` (`default`). Results are readable at once. `dependsOn` is completed first.
For the cast and overlap commands below: throws `ArgumentException` when `maxHits` is
under 1, or the results array is smaller than `commands.Length * maxHits`. An empty
command array gives a completed handle at once (the results array is still validated
first). A cast with a non-positive or NaN distance, or a zero or non-finite direction,
gives no hit. `minCommandsPerJob` only splits the work across this package's own worker
threads (values under 1 are read as 1); it does not hand work to Unity's job system.

With `maxHits` over 1 the results for command `i` occupy `results[i * maxHits ..]`. When
fewer hits were found, the slot after the last hit is set to `default`; the remaining
slots up to `maxHits` are left as they were. Ray hits are written nearest-first (the engine
returns them sorted); overlap hits have no promised order.

### RaycastCommand

One batched ray.

| Member | Status | Remark |
| --- | --- | --- |
| `from`, `direction`, `distance`, `queryParameters` | Works | As `Physics.Raycast`. Default distance is `float.MaxValue`. |
| `physicsScene` | Stored only | Kept so code compiles. Batched queries always run against the default world; never read. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only (see `physicsScene`). Same for every command below. |
| `ScheduleBatch(commands, results, minCommandsPerJob, dependsOn?)` | Works | One hit per command; runs before returning. |
| `ScheduleBatch(...)` with `maxHits` | Partly | Up to `maxHits` hits per command, nearest-first. `hitMultipleFaces` per face. |

### SpherecastCommand

One batched sphere cast.

| Member | Status | Remark |
| --- | --- | --- |
| `origin`, `radius`, `direction`, `distance`, `queryParameters` | Works | As `Physics.SphereCast`. Default distance is `float.MaxValue`. |
| `physicsScene` | Stored only | As `RaycastCommand.physicsScene`. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only. |
| `ScheduleBatch(..., maxHits?)` | Works | As `RaycastCommand.ScheduleBatch`. `hitMultipleFaces` is ignored here. |

### OverlapSphereCommand

One batched sphere overlap.

| Member | Status | Remark |
| --- | --- | --- |
| `point`, `radius`, `queryParameters` | Works | As `Physics.OverlapSphere`. |
| `physicsScene` | Stored only | As `RaycastCommand.physicsScene`. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only. |
| `ScheduleBatch(commands, results, minCommandsPerJob, maxHits, dependsOn?)` | Works | Up to `maxHits` hits per command. No order promised. |

### OverlapCapsuleCommand

One batched capsule overlap, from `point0` to `point1`.

| Member | Status | Remark |
| --- | --- | --- |
| `point0`, `point1`, `radius`, `queryParameters` | Works | As `Physics.OverlapCapsule`. |
| `physicsScene` | Stored only | As `RaycastCommand.physicsScene`. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only. |
| `ScheduleBatch(commands, results, minCommandsPerJob, maxHits, dependsOn?)` | Works | Up to `maxHits` hits per command. No order promised. |

### BoxcastCommand

One batched box cast.

| Member | Status | Remark |
| --- | --- | --- |
| `center`, `halfExtents`, `orientation`, `direction`, `distance`, `queryParameters` | Works | As `BoxCast`. Default distance is `float.MaxValue`. |
| `physicsScene` | Stored only | Stored only, as `RaycastCommand.physicsScene`. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only. |
| `ScheduleBatch(..., maxHits?)` | Works | As `RaycastCommand.ScheduleBatch`. `hitMultipleFaces` is ignored here. |

### CapsulecastCommand

One batched capsule cast.

| Member | Status | Remark |
| --- | --- | --- |
| `point1`, `point2`, `radius`, `direction`, `distance`, `queryParameters` | Works | As `Physics.CapsuleCast`. Default distance is `float.MaxValue`. |
| `physicsScene` | Stored only | Stored only, as `RaycastCommand.physicsScene`. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only. |
| `ScheduleBatch(..., maxHits?)` | Works | As `RaycastCommand.ScheduleBatch`. `hitMultipleFaces` is ignored here. |

### OverlapBoxCommand

One batched box overlap.

| Member | Status | Remark |
| --- | --- | --- |
| `center`, `halfExtents`, `orientation`, `queryParameters` | Works | As `Physics.OverlapBox`. |
| `physicsScene` | Stored only | Stored only, as `RaycastCommand.physicsScene`. |
| Constructors (with and without a `PhysicsScene`) | Works | The scene argument is stored only. |
| `ScheduleBatch(commands, results, minCommandsPerJob, maxHits, dependsOn?)` | Works | Up to `maxHits` hits per command. No order promised. |

### ClosestPointCommand

One closest-point request of a batched closest-point test. The results are the closest
points; a null, unknown or concave collider gives the input point back.

| Member | Status | Remark |
| --- | --- | --- |
| `point` | Works | The point to measure from. Also the fallback result. |
| `colliderEntityId` | Works | Which collider `EntityId` to measure against. Default (no collider) gives `point` back. |
| `position`, `rotation` | Works | Pose the collider's shape is measured at. The collider's own scale is used (see `scale`). |
| `scale` | Stored only | Stored and not applied. The collider's own scale from its Transform is used, exactly as `Physics.ClosestPoint` does. |
| Constructors `(point, Collider, ...)` and `(point, EntityId, ...)` | Works | The `Collider` form stores its `Entity`. `scale` is stored only. |
| `ScheduleBatch(commands, results, minCommandsPerJob, dependsOn?)` | Partly | Unknown or concave collider leaves the input point. |

## Messages

On every simulation step (`PhysicsRuntime.Step`), after the step and after poses are
written back, the change list of that step is sent to both sides. Handlers may destroy
or disable anything: the list is a stable snapshot for the whole dispatch, receivers are
re-checked before each call, and a side whose collider is no longer live stops that side's
dispatch. An exception in a handler is logged, not rethrown. When
`Physics.invokeCollisionCallbacks` is off, no messages are sent at all.

Which method is called depends on the phase of the pair and on whether either collider is
a sensor (trigger):

| Phase | Either side a sensor | Otherwise |
| --- | --- | --- |
| Enter (first step of contact) | `OnTriggerEnter(Collider)` | `OnCollisionEnter(Collision)` |
| Stay (every step while touching) | `OnTriggerStay(Collider)` | `OnCollisionStay(Collision)` |
| Exit (first step after separation) | `OnTriggerExit(Collider)` | `OnCollisionExit(Collision)` |

`OnTriggerStay` is only sent when `Physics.generateOnTriggerStayEvents` is on.
`OnCollisionStay` has no such gate. Exit messages have `contactCount` 0 and no contacts.

Receivers, per side:

- Every `MonoBehaviour` on the receiving collider's GameObject that declares a matching
  method, plus — when the collider belongs to a `Rigidbody` on another GameObject — every
  `MonoBehaviour` on that Rigidbody's GameObject (duplicates removed, in that GameObject
  order).
- Only scripts on active GameObjects (`activeInHierarchy`) receive. A script whose
  GameObject is switched off mid-dispatch stops receiving. The collider must still be
  live and registered when its turn comes.
- The argument is the other collider (triggers) or a `Collision` filled for this receiver
  (collisions). The `Collision` instance is shared when
  `Physics.reuseCollisionCallbacks` is on.

Method matching, once per script type:

- The method is found by name (`OnCollisionEnter` and so on), walking the inheritance
  chain from the most derived type up, public or private. A `new`/hiding method wins over
  the base one, even with a bad signature.
- Callable signatures: no parameters, or one parameter of the expected type (`Collision`
  for `OnCollision*`, `Collider` for `OnTrigger*`) or a base type of it, returning `void`
  or `IEnumerator`. An `IEnumerator` return is started as a coroutine when the script is
  active and enabled.
- Anything else (wrong return type, more than one parameter, a wrong parameter type) logs
  an error once and the slot stays empty: the method is never called.
- `OnJointBreak` breaks this pattern: only the exact expected `float` parameter counts,
  and a wrong signature is quietly skipped (no error log) instead of error-logged.

#### Compiled method names

Unity looks for its own message names in every script. When `OnCollisionEnter` takes a type that is
not Unity's own `Collision`, Unity logs "Script error: OnCollisionEnter / This message parameter has
to be of type: Collision" at every code reload. So when Unity compiles your scripts, AxlePhysics takes
the first letter off these method names in the compiled assembly: `OnCollisionEnter` becomes
`nCollisionEnter`. Your source files do not change, and the dispatcher finds both names.

Renamed: `OnCollisionEnter`, `OnCollisionStay`, `OnCollisionExit`, `OnTriggerEnter`, `OnTriggerStay`,
`OnTriggerExit` and `OnControllerColliderHit`, when the method is not static and its only parameter is
AxlePhysics' own `Collision`, `Collider` or `ControllerColliderHit`.

What you can notice:

- Stack traces and the profiler show the short name.
- Code that finds such a method by its text name no longer finds it: `SendMessage("OnTriggerEnter", ...)`,
  `Type.GetMethod("OnTriggerEnter")`, or a `UnityEvent` set to it in the Inspector. Put the work in a method
  with another name and call that from both places. `nameof(OnTriggerEnter)` has the same limit.
- A method with a base type as parameter, such as `OnCollisionEnter(object other)`, keeps its name. It is
  called, and Unity still logs its error.

### OnJointBreak

When a joint's force or torque magnitude passes a finite `breakForce` or `breakTorque`
(checked once per step, after the step; both `+Infinity` by default never break),
`OnJointBreak(float)` is sent once to every script on the joint's GameObject (not the
connected body's), with the exceeded force value (or the torque when only the torque was
exceeded), and then the joint component is destroyed. A handler exception is logged, not
rethrown.
