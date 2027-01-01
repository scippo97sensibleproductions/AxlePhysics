# Changelog

This file lists what each version of AxlePhysics contains.

## Unreleased

## 0.1.1

### Fixes

- Unity no longer logs "Script error: OnCollisionEnter / This message parameter has to be of type: Collision" for scripts that use AxlePhysics' types. The message methods get a shorter name in the compiled assembly; source files stay as they are. `SendMessage`, reflection and `UnityEvent` can no longer find these methods by their text name. See "Compiled method names" in `Documentation~/api-joints-and-contacts.md`.

## 0.1.0

The first public version. Work in progress: it replaces PhysX, it does not run beside it.

### Features

- Install: every release attaches `com.axlephysics-<version>.tgz`. **Add package from tarball** in the Package Manager installs it with no Git URL and no `init.defaultObjectFormat` change. The tarball is unsigned, so Unity prints one notice that the package has no signature. Build one locally with `./pack.ps1 -Out dist`.
- Bodies: `Rigidbody` with mass, damping, gravity, kinematic bodies, sleeping, velocity and angular velocity, forces and torques (`AddForce`, `AddTorque`, `AddExplosionForce`), `MovePosition`/`MoveRotation`, constraints, collision detection modes, and interpolation and extrapolation.
- Colliders: `BoxCollider`, `CapsuleCollider`, `SphereCollider`, `MeshCollider`, and `TerrainCollider`, all on a `Collider` base with triggers, materials, and enabled state. `PhysicsPrimitives.Create` and `PhysicsTerrain.Create` make GameObjects with these colliders instead of Unity's built-in ones.
- Materials: `PhysicsMaterial` with static and dynamic friction and bounciness, the combine modes, and `PhysicsMaterial.Create(name)`.
- Joints: `FixedJoint`, `HingeJoint`, `SpringJoint`, `CharacterJoint`, and `ConfigurableJoint`, with drives, limits, motors and springs. `ConstantForce` applies a steady force and torque.
- Queries: `Physics.Raycast` and its siblings (`RaycastAll`, `RaycastNonAlloc`, `Linecast`), `SphereCast`/`BoxCast`/`CapsuleCast` with their `All` and `NonAlloc` forms, and `OverlapBox`/`OverlapSphere`/`OverlapCapsule` with their `NonAlloc` forms.
- Queries: `Physics.ClosestPoint`, `Physics.ComputePenetration`, and `Collider.ClosestPoint` are there too, along with batched `RaycastCommand`/`SpherecastCommand`/`BoxcastCommand`/`CapsulecastCommand`/`ClosestPointCommand` and the overlap commands.
- Messages: `OnCollisionEnter`, `OnCollisionStay`, `OnCollisionExit`, `OnTriggerEnter`, `OnTriggerStay`, and `OnTriggerExit` reach the scripts on both GameObjects. `Collision` and `ContactPoint` carry the contact details. Contacts can be edited during a step through `Physics.ContactModifyEvent` and `ModifiableContactPair` (points, normal, separation, friction, bounciness, target velocity, mass scales, or ignoring one point); see the limits below.
- Settings: `Physics` gravity, bounce threshold, layer collision rules and ignored pairs (`IgnoreCollision`, `IgnoreLayerCollision`), trigger-related query flags, `Physics.Simulate` and `Physics.SyncTransforms`, and the simulation modes (FixedUpdate, Update, Script). Per-collider layer overrides (`Collider.includeLayers`, `excludeLayers`, `layerOverridePriority`, plus `Rigidbody.includeLayers`/`excludeLayers`) work. Ignoring a pair or changing a layer rule also ends contacts that already exist.
- `CharacterController`, and `WheelCollider` with friction curves, sprung masses, substeps and suspension.
- `Physics.ContactEvent` with its contact pairs, `Collider.GetGeometry`, `ImmediatePhysics.GenerateContacts` (one contact point per pair when a mesh takes part) and `PhysicsScene.RunSimulationStages`.
- Simulation runs from Unity's player loop in the same slots Unity's own physics uses. `Rigidbody` interpolation and extrapolation smooth the result between steps, and after a code reload the world is rebuilt from the components.
- The engine is Jolt's `master` with a few changes of our own, mostly for speed, from our fork. `Documentation~/jolt-fork.md` explains each one and why we forked.
- There is room for 262,144 bodies and 131,072 touching pairs of parts. A scene with more goes on, some contacts are missing, and the Console says so once. A step that needs more memory than `WorldSettings.TempBytes` gets slower instead of ending the program.
- Meshes and terrains are cooked in the background. The Editor assembly adds collider gizmos.

### Limits

- Windows x64 only. `JoltC.dll` is a Windows library; Linux, macOS, mobile, and WebGL builds are not included.
- A processor with AVX2 is required. On an older one the first use throws a clear `PlatformNotSupportedException`; `JoltRuntime.ProcessorSupported` tells you beforehand.
- Developed on Unity 7000.0.0b2 with .NET 10 and C# 14. IL2CPP and Burst are not verified.
- 3D only. There is no 2D physics.
- `ContactModifyEvent` limits: handlers must set `hasModifiableContacts` on at least one collider of the pair; trigger contacts are not edited; normal, friction, bounciness, target velocity and mass scales are shared by the whole pair (static and dynamic friction use one value); the index is ignored for those shared values; at most four contact points are edited; `GetFaceIndex` always returns `0xFFFFFFFF`; `GetMaxImpulse` returns `float.MaxValue` unless the point is ignored, and `SetMaxImpulse` with a value of 0 or less ignores the point. Handlers run on Jolt worker threads during the step.

### Not included yet

- `ContactModifyEventCCD` never fires; fast-body contacts arrive in `ContactModifyEvent` instead.
- `Cloth`.
- `ArticulationBody`.
- 2D physics (`Physics2D` and the 2D colliders).
