# AxlePhysics architecture

This document describes how the AxlePhysics package is built inside. It is for you if you want to change the package itself: it says
which layer and class a change belongs to, and how to test it. If you only want to use the engine, read [`guide.md`](guide.md) and
[`README.md`](../../README.md) instead.

| You want to | Read |
|---|---|
| find the place for a change | sections 2 and 5 |
| know what runs in one step | section 3 |
| know what may run on which thread | section 4 |
| test a change | section 9 |

A "step" is one call to `PhysicsWorld.Step`, or the matching step slot in the player loop. A "body" is one thing in the world
that can stand still, move only when told, or fall freely. A "collider" is one shape on a body. "The Editor" means the Unity
Editor.

## 1. Goal and rules

AxlePhysics gives Unity 7 projects a physics engine built on Jolt 5.7.0 in place of PhysX. It replaces PhysX completely; it
does not run beside it. In Unity: Edit > Project Settings > Physics, set GameObject SDK to None, restart the Editor.

The following rules hold for the whole package:

1. **The engine core is plain C#.** `Package/Core` uses no Unity type. The same code runs in Unity, in tests, and in a plain
   .NET program (section 11).
2. **Jolt runs multithreaded.** A step is solved by Jolt's worker threads (`JobSystemThreadPool`). Code that must follow
   those runs is listed in section 4.
3. **Unity's names and behaviour are the target.** The Unity layer gives Jolt types Unity's names (`Rigidbody`, `BoxCollider`)
   and members (`Physics.Raycast`, `OnCollisionEnter`), so game code barely changes. Where Jolt has no matching value, the
   Unity layer stores one and reads it back (for example `Joint.massScale`).
4. **Reusable and easy to update.** The package keeps to published APIs, pins the exact Jolt source it ships, and never edits
   the generated binding by hand (section 10). Nothing in the package knows about any one game.
5. **Nothing fails without a message.** Invalid input throws with a reason, or is refused before it reaches Jolt. Code that
   runs on Jolt's workers never throws at native code (section 4).
6. **No allocations per step.** Stepping code reuses buffers. Shaped changes (a new body, a set of colliders) may allocate;
   a settled step does not.

`Tests/ReuseRulesTests.cs` checks rule 1 and the public surface of the core (section 2). `Package/CHANGELOG.md` lists what
each version contains.

## 2. Layers

The package is `com.axlephysics`, version 0.1.0. Its root is this repository folder; the Unity package is the subfolder
`Package/`. Each layer, with what it may use and what it owns:

| Layer | May use | Owns |
|---|---|---|
| `Package/Native` | nothing (generated C#) | the Jolt C binding and `win-x64/JoltC.dll` |
| `Package/Core` | .NET only, plus `Package/Native` | the engine without any Unity type: worlds, bodies, shapes, joints, queries, contacts |
| `Package/Unity` | Core, UnityEngine | Unity's names and behaviour: components, the player loop, pose sync, messages |
| `Package/Unity/Editor` | Unity, Core | collider gizmos in the Scene view |
| `Package/CodeGen` | .NET, Unity's compilation pipeline | the renaming of message methods in compiled scripts |

`Native` is generated from the Jolt C source. Never edit it by hand; `update-jolt.ps1` replaces it (section 10).
`Package/Native/VERSION.json` names the binding package, the Jolt version, the source commit and the DLL hash, so source
and DLL always belong together. See [`Third Party Notices.md`](../Third%20Party%20Notices.md).

The core is one assembly, `AxlePhysics` (`Package/Core/AxlePhysics.asmdef`). It has no reference besides .NET and the
binding it compiles in. The Unity layer must not use Unity's own physics types either: the `-Unity` check (section 9) compiles it
without Unity's physics modules, so a use of one stops that build.

Two tests guard the layers:

- `Tests/ReuseRulesTests.cs` — `LibraryNeedsOnlyDotNet` fails when the core assembly references anything but `System.*`;
  `PublicApiShowsNoBindingTypes` fails when a public Core type shows a binding type (`Evergine.*`) in its fields,
  properties, methods or constructors. A public Core type that needs a shape handle at all uses `IntPtr` instead.
- The layer rule itself: `Core` never says `UnityEngine`, and `Unity` never says `Evergine`. A new line of either kind
  breaks the build or the tests above.

## 3. One step

Steps are fixed-size. In Unity, the player loop calls `PhysicsRuntime.Step` in Unity's own physics slots (`PhysicsLoop`).
Without Unity, `PhysicsWorld.Step(seconds)` is the whole step. The stages, in order:

```
Unity layer, main thread only:
  PoseSync.Pull          transforms -> bodies (moved, scaled, layers)
  PhysicsRuntime.PrepareQuery / BodyHost.Flush   queued changes -> bodies and shapes
  ApplyQueuedMoves       MovePosition/MoveRotation queued by game code
  ApplyJoints            queued joint changes -> constraints
Core, PhysicsWorld.Step(seconds):
  Forces.Flush           forces collected between steps -> Jolt
  Bodies.BeginStep       stopped kinematic bodies that are no longer moved
  Mass.HoldFrozenAxes    zero velocities on frozen axes
  Context.Step           Jolt solves the step on its workers
  ContactRecorder.Drain  per-worker records -> sorted lists
  ContactTracker.Update  records + removals -> Enter/Stay/Exit changes
  ActivePoses.Read       awake bodies -> poses and velocities
  PushPoses              -> PoseInterpolator
Unity layer, main thread only:
  CheckBreaks            joints over their break force/torque
  PoseSync.Push          bodies -> transforms
  MessageDispatcher.Dispatch   OnCollision.../OnTrigger... calls
```

1. **Read the transforms.** `PoseSync.Pull` runs a `ReadJob` over every tracked transform and writes moved bodies with
   `BodyStore.SetPose`, scales with a host flush, and layer changes with colliders. Static colliders' moves arrive through
   the same path. `BodyHost.Flush` then applies every queued component change: it builds the body shape from the host's
   colliders (`CompoundBuilder`), computes mass properties (`BodyInertia`), and creates, reshapes or destroys the Jolt
   body. `PhysicsRuntime.PrepareQuery` runs the flush queue; every state read and every query calls it first, so a change
   made in game code is visible to the next read. `ApplyJoints` does the same for joint changes.
2. **Flush the forces.** `ForceAccumulator.Flush` turns the four force modes collected since the last step into Jolt calls:
   plain forces and torques go through `AddForceAndTorque`, impulse-like modes add velocity directly. The accumulator is
   empty afterwards.
3. **Stop what no longer moves.** `BodyStore.BeginStep` zeroes the velocity of kinematic bodies that were moved last step and not moved
   again, because Jolt keeps a moved kinematic body moving (it only sets a velocity). `BodyMass.HoldFrozenAxes` zeroes
   velocity components on frozen axes, which Jolt keeps if set directly.
4. **Run Jolt.** While `WorldContext.IsStepping` is true, Jolt's worker threads solve the step. The contact callbacks run
   here (section 4). `PhysicsWorld.Step` also invalidates the contact cache of every body with a modifiable collider
   before the step, so edits made by an editor callback are seen.
5. **Collect and order the contacts.** During the step, `ContactRecorder`'s callbacks copy each manifold into a per-thread
   buffer. `Drain` then merges the buffers and sorts records and removals by (body A, sub-shape A, body B, sub-shape B),
   so the step's results do not depend on the worker that produced them. `ManifoldView` (`Package/Core/ManifoldView.cs`)
   reads the manifold straight from memory by byte offsets, for the normal, penetration depth, sub-shape ids, point count,
   and the points on both bodies. The test `ManifoldLayoutMatchesNativeCalls` in `Tests/ContactEditingTests.cs` compares
   those reads with Jolt's own `ContactManifold_*` calls, so a Jolt update that changes the layout fails the tests.
6. **Name the changes.** `ContactTracker.Update` turns records and removals into Enter, Stay and Exit changes per collider
   pair. It processes records before ends, so moving between triangles of one mesh in one step reads as Stay. The common
   case is one lookup per contact: `_subMap` maps a sub-shape pair to its pair state, and a second dictionary lookup in
   `_pairMap` happens only when a new pair starts or the colliders changed under the contact. Contacts kept only because
   both bodies fell asleep are held as resting: Jolt ends a contact when bodies sleep and adds it again
   when they wake, and Unity reports neither (trigger stays are the exception; a sleeping trigger pair still sends Stay).
7. **Read the poses.** `ActivePoses.Read` copies every awake rigid body (pose, linear and angular velocity) into flat
   arrays, above 256 bodies in parallel. `PhysicsWorld.PushPoses` pushes those poses, plus the final poses of bodies that
   fell asleep this step, into `PoseInterpolator`. Sleepers stay untracked, so a sleeping body keeps the pose it fell
   asleep at.
8. **Write back and report.** `PoseSync.Push` writes active, just-asleep and teleported bodies to their transforms, parents
   before children. Between steps in FixedUpdate mode, `PoseSync.Interpolate(alpha)` instead writes the interpolated poses. `MessageDispatcher.Dispatch` then calls the collision and trigger messages on scripts on both sides.

Two things close a step. `PhysicsWorld.Step` rethrows the first recording error, if any, as "Contact recording failed
during the step." And `ContactRecorder.TakeRecordingError` reports a recorder failure only once, so one failure does not
stop every later step.

## 4. Threads

Three kinds of thread run this code:

- **The main thread** owns components, transforms and every queued change. Connectivity from game code goes through
  `PhysicsRuntime`'s queues (`s_dirty`, `s_jointDirty`, `s_moveQueue`) and is applied by `PrepareQuery`/`Flush` or by
  `ApplyJoints` here.
- **Jolt's worker threads** (`WorldSettings.WorkerThreads` besides the caller) run the solver and the callbacks below.
- **The thread pool** runs shape cooking (section 7). `ParallelRanges` (`Package/Core/ParallelRanges.cs`) splits its own
  loops over the pool without allocating per call, with the caller taking part. It reads pose arrays above 256 bodies
  (`ActivePoses.Read`), evaluates interpolation above 512 bodies (`PoseInterpolator.Evaluate`), and runs batched queries
  (`BatchQueries`). Queries (rays, overlaps, sweeps) are safe from any thread between steps, including the workers of a
  batch.

Jolt's job system is separate: `WorldContext` creates it with `JobSystemThreadPool_Create` when `WorkerThreads` is over
zero, and with the single-threaded job system when it is zero. The caller that steps the world is not counted in
`WorkerThreads`.

**The "only between steps" rule.** While a step runs, `WorldContext.IsStepping` is true, and every world change checks it
and throws: creating, moving or destroying a body, setting mass or frozen axes, creating joints, changing layers, ignored
pairs, collider tables, materials, or the contact modifier and editor. Nothing on this list may run from a callback.
Queries are the exception: they do not change the world, and the native query object is safe to use from any thread
between steps. `WorldContext.RulesChanged` and layer or pair changes are checked the same way.

What runs on Jolt's workers during a step, and may not touch the world:

- `ColliderTable.Modify` — combined friction and bounce per contact, from the two colliders' materials.
- `ContactRecorder`'s added/persisted/removed callbacks — the records described in sections 3 and 6.
- The contact editor (`ContactModification.Editor`, wrapping `EditableContact`) at most once per pair per modifiable
  collider.
- `IgnoredPairs.ShouldCollide` — the pair filter, consulted when Jolt creates a pair.
- The query collectors in place of the main query path when queries run on pool threads (`RayQueries`, `SweepQueries`,
  `OverlapQueries`).

These callbacks take plain data (`ContactRecord`, `EditableContact`) and read shared tables that are only written between
steps (`ColliderMap`, `ColliderTable`, `LayerMatrix` masks, `LayerOverrides`, the joined-bodies set in `JointStore`).
`ColliderMap` is written only between steps, so worker threads read it without locks. The four bytes of each collider's
layer, trigger, modifiable and material-default flags stay reachable from the workers.

**Exceptions must not leave those callbacks.** Native code calls into managed code through function pointers; an unhandled
exception there has no managed caller to catch it, so the process dies. Every callback above is wrapped, and its error is
kept for the stepping thread instead: `ContactRecorder` stores a modifier or editor error (read by
`PhysicsWorld.TakeEditorError`) and a recording error (thrown by `PhysicsWorld.Step` after the step). A failing modifier
or editor leaves the contact's settings unchanged. `IgnoredPairs.ShouldCollide` answers "collide" when anything goes
wrong, so a broken filter never silently drops a pair.

Derived code to add later must follow the same shape: worker code reads plain data, never throws across the boundary, and
hands its errors to the stepping thread.

## 5. Where to find things

| Question | File |
|---|---|
| How does one step run, and in what order? | `Package/Core/PhysicsWorld.cs` (`Step`) |
| What does the native world own, and when may it change? | `Package/Core/WorldContext.cs` |
| How are bodies created, moved, reshaped, destroyed? | `Package/Core/BodyStore.cs` |
| Where do mass, inertia, damping, frozen axes live? | `Package/Core/BodyMass.cs` |
| How do forces turn into Jolt calls? | `Package/Core/ForceAccumulator.cs` |
| Which bodies are awake, and their poses? | `Package/Core/ActivePoses.cs` |
| How is interpolation between steps done? | `Package/Core/PoseInterpolator.cs`, `Package/Unity/PoseSync.cs` |
| How are contacts recorded and ordered? | `Package/Core/ContactRecorder.cs` |
| How are Enter/Stay/Exit named? | `Package/Core/ContactTracker.cs` |
| How can a contact's solver settings be changed? | `Package/Core/ContactRecorder.cs`, `ContactEditing.cs`, `ColliderTable.cs` |
| How does a surface material combine? | `Package/Core/SurfaceMaterial.cs` |
| How do layers collide, and per-collider overrides? | `Package/Core/LayerMatrix.cs`, `Package/Core/LayerOverrides.cs` |
| How are ignored pairs stored and checked? | `Package/Core/IgnoredPairs.cs` |
| Which collider does a sub-shape belong to? | `Package/Core/ColliderMap.cs`, `Package/Core/ColliderTable.cs` |
| How are rays cast? | `Package/Core/Queries/RayQueries.cs` |
| How are overlaps tested? | `Package/Core/Queries/OverlapQueries.cs` |
| How are shape sweeps (casts) done? | `Package/Core/Queries/SweepQueries.cs` |
| How are two shapes tested without a world? | `Package/Core/Queries/ShapePairs.cs` |
| How are joints stored and driven? | `Package/Core/JointStore.cs`, `Package/Core/DistanceJoint.cs` |
| How is a capsule character stepped, and the wheel model? | `Package/Core/CharacterMover.cs`, `WheelModel.cs`; the Unity layer exposes them as `CharacterController` (`Package/Unity/CharacterController.cs`) and `WheelCollider` / `WheelSimulation` (`Package/Unity/WheelCollider.cs`, `WheelSimulation.cs`) |
| How are world snapshots saved and restored? | `Package/Core/WorldSnapshot.cs` |

| Question | File |
|---|---|
| Who owns the world, and who belongs to which body? | `Package/Unity/PhysicsRuntime.cs`, `Package/Unity/BodyHost.cs` |
| How does a step start in Unity, and which slots? | `Package/Unity/PhysicsLoop.cs` |
| What does `Rigidbody` store, apply and queue? | `Package/Unity/Rigidbody.cs`, `Package/Unity/Rigidbody.Forces.cs` |
| What does a collider store, cache and apply? | `Package/Unity/Collider.cs` |
| How is one collider's shape built? | `MeshCollider.cs`, `TerrainCollider.cs`, and the primitive collider files in `Package/Unity/` |
| How are meshes and terrains cooked in the background? | `Package/Unity/MeshCooking.cs`, `Package/Unity/TerrainCooking.cs` |
| What are the settings and the ignored-pair functions? | `Package/Unity/Physics.cs` |
| What do the casts and overlaps call? | `Package/Unity/Physics.Casts.cs`, `Physics.Overlaps.cs`, `Physics.Pairs.cs` |
| What do the batched queries run? | `Package/Unity/BatchQueries.cs`, `BatchQueries.Shapes.cs` |
| How are poses moved to and from transforms? | `Package/Unity/PoseSync.cs` |
| How are collision and trigger messages sent? | `Package/Unity/MessageDispatcher.cs`, `MessageHandlers.cs` |
| Why is `OnCollisionEnter` called `nCollisionEnter` in a stack trace? | `Package/CodeGen/MessageNames.cs`, `MessagePostProcessor.cs`; for Unity's MSBuild route also `Package/Unity/AxlePhysics.Unity.Build.props` |
| How are contacts made modifiable? | `Package/Unity/ContactModification.cs`, `ModifiableContactPair.cs` |
| What does a joint component store, and how is it applied? | `Package/Unity/Joint.cs` and the joint files beside it |
| What do query shapes do? | `Package/Unity/QueryShapes.cs` |
| What draws colliders in the Scene view? | `Package/Unity/Editor/ColliderGizmos.cs` |

## 6. Collision rules

Four rules decide whether two colliders collide. All of them are read on Jolt's workers during a step, so all of them
change only between steps.

1. **Layers.** `LayerMatrix` holds 32 Unity layers, two Jolt object layers per layer (still and moving) plus the
   `PerCollider` pair. When every collider of a body shares one layer, `ColliderMap.UniformLayer` returns that layer and
   `PhysicsWorld.UpdateLayer` puts it on the Jolt body, so Jolt skips ignored layer pairs itself. `LayerMatrix.PerCollider`
   is used only when the body's colliders have mixed layers, no layers, or the body has an include override:
   then Jolt makes the pair and `IgnoredPairs.ShouldCollide` checks the two collider layers. `Physics.IgnoreLayerCollision`
   turns a rule on or off; the call also updates the stored masks that are reapplied to a new world.
2. **Per-collider overrides.** `LayerOverrides` gives one collider its own include/exclude masks and a priority, over its
   layer byte in `ColliderTable`. Where two overrides disagree, the higher priority wins; a tie answers "do not collide".
   A layer neither mask mentions falls back to the layer matrix. Overrides are read from the workers, so a change is
   between steps only.
3. **Ignored pairs.** `IgnoredPairs` holds pairs of collider ids that must not collide, however their layers are set. The
   Unity layer writes them with `Physics.IgnoreCollision`. `IgnoredPairs.Forget` frees a destroyed collider's pairs and
   its override.
4. **Joined bodies.** A joint whose `BodiesCollide` is false keeps its two bodies from colliding. `JointStore` refcounts
   such pairs; `IgnoredPairs.ShouldCollide` asks it while a step runs, which is safe because the pair set only changes
   between steps.

Two more worker rules sit beside these:

- A pair of two non-dynamic, non-sensor bodies never forms a contact (the still-overlap rule in `IgnoredPairs`).
- A collider flagged as a trigger makes its contacts sensors: `ColliderTable.Modify` sets `Sensor` on the tuning struct.

**Why cached contacts are dropped when a rule changes.** While two bodies barely move, Jolt reuses their last contact
without asking its filters again. A pair that becomes ignored, or whose layer rule flips, would go on colliding from its
cached contact. So every place that changes a rule must call `WorldContext.RulesChanged(body)`, which drops the cached
contacts of that body. `PoseSync` does it after a layer change, and `JointStore` when a joint starts or stops keeping its bodies apart.
For the same reason `PhysicsWorld.Step` drops them for bodies with a modifiable collider. `RulesChanged` throws while stepping, like every change.

## 7. Shapes

A native shape handle (`IntPtr`) is reference-counted by Jolt. Exactly one owner holds each reference, and the owner differs
by kind:

| Shape | Owner of the reference |
|---|---|
| Unity collider shape (`Collider.TryGetShape`) | the collider component, until its scale changes or it is destroyed |
| Cooked mesh or terrain shape (`MeshCooking`/`TerrainCooking`) | the `ShapeCache`; a caller that keeps the shape adds its own reference |
| Body shape (`CompoundBuilder.Build`) | the body creation path; the caller releases its root reference after `BodyStore.Create`/`SetShape` |
| `PrimitiveShapes.Box/Sphere/Capsule` result | the caller |
| Query shape (`QueryShapes` over Core `ThreadShapes`) | the per-thread cache in Core (sixteen entries) |

The body keeps its own reference to the shape it was created with. `BodyStore.SetShape` says so in its summary: "The caller
keeps its own shape reference." The two sides must agree, or a shape is freed twice or leaked. `ShapeTools.AddRef` /
`ShapeTools.Release` are the Core wrappers; they ignore `IntPtr.Zero`.

- **Caching.** A collider keeps one shape per scale, cached against the scale it was built for with a small tolerance
  (0.02%), so a wobbling animated bone does not re-cook its hull every step. `TryGetShape` rebuilds only when the scale
  has moved past the tolerance. Stateless query shapes (box, sphere, capsule casts and overlaps) are cached per thread by
  radius and size; a replaced entry is released.
- **Cooking in the background.** Meshes and terrains are cooked off the main thread. `MeshCooking.Prewarm` copies the mesh
  data on the main thread (Unity mesh data may only be read there) and starts a `ShapeCache.GetOrCook`; `MeshCooking.Get`
  asks for the same entry with `GetNow`, which cooks on the calling thread when the key is new, so pool threads cannot
  starve and deadlock. The cache owns one reference per entry; a caller that keeps a shape adds one more. A failed cook
  removes its own entry and reports once per mesh or terrain. `Physics.BakeMesh` is a no-op for the same reason:
  cooking happens by itself in the background. `ShapeCache.Remove` releases the cache's
  reference, waiting for a running cook to finish if needed.
- **Building.** `CompoundBuilder.Build` turns placed collider shapes into one body shape: a single part reuses its shape
  (with a reference added, or rotated), several parts become a static compound. A requested centre of mass wraps the
  result in an offset shape. `BodyInertia.Compute` then works out the volume-weighted centre of mass and the principal
  inertia diagonal from the same parts, in body space.

## 8. Code reloads in the Editor

A code reload in the Editor (a script recompile, entering play mode) must not leave the old native world behind. The
player loop part calls `PhysicsRuntime.Shutdown` on code unloading (`PhysicsLoop.OnCodeUnloading`), on quitting, and when
leaving play mode in the Editor. `Shutdown` disposes the world and clears runtime state, and does not go through Unity's
own physics.

What shutdown clears, and what a new world rebuilds:

- **Gone with the world:** the `PhysicsWorld` and its Jolt context, per-thread buffers, pose-interpolation tracks, every
  `BodyId` and `ColliderId`, the pose-sync slots and their native arrays, the cooked-shape caches (`MeshCooking.Clear`,
  `TerrainCooking.Clear`), and the collider shape references (`Collider.ReleaseAllShapes`). Contact-modification buffers
  and entries are disposed.
- **Kept:** components stay registered (collider, rigidbody and joint lists). Settings that live outside the world —
  `Physics.gravity`, bounce threshold and layer masks — are reapplied when the next world is created. A disabled joint
  stays listed.
- **Rebuilt on next use:** the world is created lazily by `PhysicsRuntime.World` and registers itself in `Physics`'s
  settings. Hosts marked dirty by shutdown create fresh bodies on the next flush (a `BodyHost.Flush`), or when a body is
  queried. A collider whose shape changed re-cooks on the next `TryGetShape`. Joints rebuild their constraints on the
  next step (`PhysicsRuntime.ApplyJoints`).

After the reload the simulation looks unchanged: poses are read from the components themselves, and the world is rebuilt
from them. Positions, velocities stored on components, and joint frames are re-read; native solver state is not kept.

## 9. Testing

Three checks cover the code. Run them from the repository folder. `./check.ps1 -Slice all` is the first of them.

| Check | What it proves | Needs |
|---|---|---|
| `./check.ps1 -Slice all` | the core tests in `Tests/` pass (plus `ReuseRulesTests`) | .NET 10 SDK, Git |
| `./check.ps1 -Slice unity-tests -UnityTests` | the Unity layer's tests pass against `FakeUnity` | .NET 10 SDK, Git, an installed Unity 7 Editor |
| `./check.ps1 -Slice unity -Unity` | `Package/Unity` compiles for Editor and player | .NET 10 SDK, Git, an installed Unity 7 Editor |

`UnityManaged` may point at another Editor's `Data/Managed/UnityEngine` folder. Failing output is printed by `dotnet test`
or `dotnet build`, and is the evidence that a change is wrong; a passing check does not prove the game feels the same.

`check.ps1` builds from git's staged versions and copies only the files named with `-Files` over them, in a private
temporary folder, so half-finished edits elsewhere in the tree never reach a check. A `-Slice` name is the folder for that
run, and `-Filter` selects tests by name. No check starts the Editor, and no check edits the working tree.

### The stand-in for Unity in `FakeUnity`

`FakeUnity/` is a small stand-in for the parts of Unity the Unity layer uses, so its tests run without the Editor. The
files are `Engine.cs` (clock, player loop, mesh data, transform jobs, native arrays), `Objects.cs` (objects, game objects,
components, coroutines, behaviours), `Primitives.cs` (`Renderer`, `MeshFilter`, `CreatePrimitive`), `Terrain.cs`
(terrain data and callbacks) and `MeshUvs.cs` (mesh UV channels).

Two limits to know about. Simple structs (`Vector3`, `Quaternion`, `EntityId` and the like) come from the real UnityEngine
modules, because the Unity layer's own code uses them; everything that needs the engine comes from `FakeUnity`, whose types
win over the referenced ones because they are source. And the stand-in records calls instead of running them: `Debug`
records log calls, transform jobs run at once on the calling thread, and an engine call that is not faked crashes the test
process. Messages (`OnEnable`, `FixedUpdate`, and so on) are raised by hand through `FakeEngine.Frame(seconds)`, stepped
by the test.

## 10. How to add a feature, and how to update Jolt

To add a feature:

1. **Decide the layer.** Engine mechanics go to `Core` (it never mentions Unity); Unity names and component behaviour go
   to `Unity`. A Core public type must not show a binding type (section 2). If the feature needs a Unity type, it belongs
   in the Unity layer, over a plain Core type.
2. **Shape the public surface.** New Core types follow the table in `Tests/ReuseRulesTests.cs`: hand out `IntPtr` for
   shapes, `BodyId`/`ColliderId` for bodies and colliders, and plain structs for data. A new Unity component follows the
   existing ones: serialized `m_` fields, properties that no-op at the current value, and a change that marks the host
   dirty rather than writing into the world at once.
3. **Wire the flush.** A component change is queued (`PhysicsRuntime.MarkDirty`, `MarkJointDirty`, `QueueMove`) and applied
   before the step. State reads call `PrepareQuery` first, so the change is visible without stepping.
4. **Test it where it lives.** Core mechanics in `Tests/`; Unity behaviour in `UnityTests/` over `FakeUnity`; anything that
   must not use Unity's physics types in the `-Unity` build.
5. **Log it.** Add a line to `Package/CHANGELOG.md` under the next version.

To update Jolt, run from the repository folder:

```powershell
./update-jolt.ps1 -List
./update-jolt.ps1 -Version <version> -Try
./update-jolt.ps1 -Version <version>
```

The script downloads the NuGet package `evergine.bindings.joltphysics` and the C# source of the exact commit it was built
from, builds `JoltC.dll` of that Jolt version with AVX2 and the changes of [our Jolt fork](jolt-fork.md) (`build-jolt.ps1`, which needs Visual Studio with C++ and Clang, and CMake;
GitHub's Windows runners have them), writes all of it into `Package/Native` in a temporary copy, and runs the core tests there. Only when they pass does it
replace `Package/Native` in the tree, and it prints the `git diff --stat` command to review. `-Try` tests and changes
nothing. `Package/Native/VERSION.json` records the package, Jolt version, commit, commit of the fork and DLL hash of the installed release. If
a new version changes Jolt's functions, the build errors point at the lines in `Package/Core` to adapt. Passing tests do
not prove that a game feels the same: try it before keeping an update. In Unity, restart the Editor so it loads the new
DLL.

On GitHub this happens by itself. The fork merges Jolt's `master` every week (its own workflow, see [the fork document](jolt-fork.md)). `.github/workflows/jolt-update.yml` runs `auto-update.ps1` every day: when there is a newer binding or a new commit in the fork, it runs
`update-jolt.ps1`, checks with `compare-speed.ps1` that nothing got slower, raises the patch version and adds a changelog line. The workflow then commits, tags and publishes a release. If `Package/`
holds changes that are not in the last release, it commits the update but leaves the release to a person.

## 11. Use without Unity

This section describes a possibility, not a supported feature. The engine core (`Package/Core/AxlePhysics.asmdef`) needs
only .NET and the `JoltC.dll` beside it (Windows x64), and runs in any .NET program on that platform. The Unity layer does not run
without Unity. No support, packaged tooling or tests are provided for other hosts.

### What the Unity layer relies on

The Unity layer is written against Unity's object model and frame loop. Another engine with similar concepts would have to
supply the same services for the layer to run unmodified:

| Service | Used for |
|---|---|
| `GameObject`, `Transform`, `Component` | owning colliders and rigidbodies, reading world poses, finding the nearest `Rigidbody` above |
| `MonoBehaviour` messages and `StartCoroutine` | `OnEnable`/`OnDisable`/`OnDestroy` registration, `FixedUpdate`, message dispatch |
| The player loop (`PlayerLoop`) | stepping in Unity's physics slots in FixedUpdate, Update and Script modes, interpolation between steps |
| `Time` (`deltaTime`, `fixedDeltaTime`, `time`, `fixedTime`) | step lengths and the interpolation alpha |
| `Application` (`isPlaying`, `quitting`) and `Debug` | deciding whether to register, and logging |
| `Mesh`, `MeshFilter`, `Renderer` | cooking mesh colliders, primitive creation, hit triangle data and UVs |
| `TerrainData` (`GetHeights`, `GetHoles`, `size`), `TerrainCallbacks` | cooking terrain colliders |
| `ScriptableObject` | physics materials |
| `NativeArray`, jobs (`IJobParallelForTransform`, `JobHandle`) | pose reads, batched queries, contact modification buffers |
| Editor-only: `EditorApplication`, gizmos, preview scenes | play-mode install and uninstall, collider drawing, keeping preview objects out |

`FakeUnity` shows a small version of this list: a hand-stepped player loop, recorded logging, main-thread-copied mesh
data, and transform reads that run at once on the calling thread. It still borrows simple structs (`Vector3`,
`Quaternion`, `EntityId`, and the like) from Unity's own libraries, because the Unity layer's code uses them directly.

### The core alone, in a plain program

A program that uses only the core needs a `PhysicsWorld`, two shapes from `PrimitiveShapes`, and `BodyStore.Create`. This
example drops a box on a floor and prints its height after 60 steps. Every call in it is taken from `Tests/`:

```csharp
using System;
using System.Numerics;
using AxlePhysics;

using var world = new PhysicsWorld(new WorldSettings { WorkerThreads = 2 });

// Floor, in place at y = 0.
IntPtr floorShape = PrimitiveShapes.Box(new Vector3(20f, 1f, 20f));
BodyDesc floor = BodyDesc.Default;
floor.Shape = floorShape;
floor.Kind = BodyKind.Static;
floor.Pose = new Pose(new Vector3(0f, -0.5f, 0f), Quaternion.Identity);
world.Bodies.Create(floor, IntPtr.Zero, new[] { new ColliderId(1u) });

// A box falling from y = 2.
IntPtr boxShape = PrimitiveShapes.Box(new Vector3(1f, 1f, 1f));
BodyDesc boxDesc = BodyDesc.Default;
boxDesc.Shape = boxShape;
boxDesc.Kind = BodyKind.Dynamic;
boxDesc.Pose = new Pose(new Vector3(0f, 2f, 0f), Quaternion.Identity);
BodyId box = world.Bodies.Create(boxDesc, IntPtr.Zero, new[] { new ColliderId(2u) });

for (int i = 0; i < 60; i++) world.Step(0.02f);

Console.WriteLine(world.Bodies.GetPose(box).Position.Y);
```

The core world is created with `new PhysicsWorld(settings)` and stepped with `world.Step(seconds)`. Bodies are created with
`world.Bodies.Create(desc, compound, colliderIds)`; `BodyDesc.Default` is identity pose, gravity 1, friction 0.6, sleeping
allowed. Poses are read with `world.Bodies.GetPose(body)`. This is the same API the tests use; see `Tests/PhysicsWorldTests.cs`
for the fuller form, including contact changes and forces.
