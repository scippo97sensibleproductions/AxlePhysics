# AxlePhysics guide

This guide is for a developer who wants to use AxlePhysics in a Unity project and has not used it before.
After it, you can switch off PhysX, point your scripts at AxlePhysics, and run many queries at once.

AxlePhysics gives Unity 7 projects a physics engine built on Jolt 5.7.0 in place of PhysX.
Its types carry Unity's names and members (`Rigidbody`, `BoxCollider`, `Physics.Raycast`, `OnCollisionEnter` and so on)
in the namespace `AxlePhysics.Unity`, so game code barely changes.
It replaces PhysX and does not run beside it.

*A body* is a `Rigidbody` with its colliders.
A *collider* is a shape on a GameObject, such as a `BoxCollider`.
A *contact* is where two colliders touch or overlap.
*The Editor* is the Unity Editor.

| You want to | Read |
|---|---|
| switch a project over | sections 1 to 4 |
| know when your code runs | section 5 |
| work around differences from PhysX | section 6 |
| run many queries at once | section 7 |
| make physics cheaper | section 8 |
| understand a message | section 9 |

[`architecture.md`](architecture.md) describes the engine itself.
[`api-bodies-and-queries.md`](api-bodies-and-queries.md) and [`api-joints-and-contacts.md`](api-joints-and-contacts.md) list the members.

## 1. Before you start

**Back up or commit first.** Switching off PhysX means Unity's own physics components stop working,
and scenes and prefabs still hold those components.
If you change your mind, restore from the backup.

In short, the switch is:

1. Switch off PhysX (section 2). Unity's own physics components stop working from now on.
2. Point your scripts at AxlePhysics with one alias file per assembly (section 3).
3. Move prefabs and scenes so their physics components refer to AxlePhysics types (section 4).

AxlePhysics is work in progress, version 0.1.0.
It runs on Windows x64 only, 3D only, no 2D.
It was developed on Unity 7000.0.0b2.
IL2CPP, Burst and other platforms are not verified.

Not there yet: `Cloth`, `ArticulationBody`.
The README has our speed comparison with PhysX.

## 2. Switch off PhysX

AxlePhysics replaces PhysX and does not run beside it.
In Unity: **Edit > Project Settings > Physics**, set **GameObject SDK** to **None**, restart the Editor.

Do not skip this step. AxlePhysics takes over the places where Unity steps its own physics, and the two engines never see each other's objects.
Running both is not supported.
After this step, Unity's own physics components stop working:
your scripts must use the `AxlePhysics.Unity` types (section 3), and scenes and prefabs must hold those types (section 4).

## 3. Point your scripts at AxlePhysics

A project switches its scripts with one file per assembly,
with lines like `global using Rigidbody = AxlePhysics.Unity.Rigidbody;`.
Such an alias wins over `using UnityEngine;`.
The assembly definition of that assembly must also reference `AxlePhysics.Unity`.

Create one file per assembly that names a physics type. One for the common types looks like this:

```csharp
global using Rigidbody = AxlePhysics.Unity.Rigidbody;
global using Collider = AxlePhysics.Unity.Collider;
global using BoxCollider = AxlePhysics.Unity.BoxCollider;
global using SphereCollider = AxlePhysics.Unity.SphereCollider;
global using CapsuleCollider = AxlePhysics.Unity.CapsuleCollider;
global using MeshCollider = AxlePhysics.Unity.MeshCollider;
global using TerrainCollider = AxlePhysics.Unity.TerrainCollider;
global using Physics = AxlePhysics.Unity.Physics;
global using PhysicsMaterial = AxlePhysics.Unity.PhysicsMaterial;
global using RaycastHit = AxlePhysics.Unity.RaycastHit;
global using Collision = AxlePhysics.Unity.Collision;
global using ContactPoint = AxlePhysics.Unity.ContactPoint;
global using Joint = AxlePhysics.Unity.Joint;
global using HingeJoint = AxlePhysics.Unity.HingeJoint;
global using SpringJoint = AxlePhysics.Unity.SpringJoint;
global using FixedJoint = AxlePhysics.Unity.FixedJoint;
global using CharacterJoint = AxlePhysics.Unity.CharacterJoint;
global using ConfigurableJoint = AxlePhysics.Unity.ConfigurableJoint;
global using ConstantForce = AxlePhysics.Unity.ConstantForce;
global using ForceMode = AxlePhysics.Unity.ForceMode;
global using RigidbodyConstraints = AxlePhysics.Unity.RigidbodyConstraints;
global using RigidbodyInterpolation = AxlePhysics.Unity.RigidbodyInterpolation;
global using CollisionDetectionMode = AxlePhysics.Unity.CollisionDetectionMode;
global using QueryTriggerInteraction = AxlePhysics.Unity.QueryTriggerInteraction;
global using PhysicsMaterialCombine = AxlePhysics.Unity.PhysicsMaterialCombine;
global using SimulationMode = AxlePhysics.Unity.SimulationMode;
global using RaycastCommand = AxlePhysics.Unity.RaycastCommand;
global using QueryParameters = AxlePhysics.Unity.QueryParameters;
```

Do not write `using AxlePhysics.Unity;` beside `using UnityEngine;`: names that exist in both are then ambiguous unless an alias covers them.
Keep the file to the types your assembly uses, and add the joint settings or other batch commands when you need them. One alias file per assembly is enough; do not copy it into assemblies that never name a physics type.

Assemblies whose scripts use these types by reflection only may need an entry for `AxlePhysics` and `AxlePhysics.Unity` in the project's own `link.xml` when managed stripping is High.

In the assembly definition (`.asmdef`) of that assembly, add `AxlePhysics.Unity` to `references`:

```json
{
    "name": "MyAssembly",
    "references": [
        "AxlePhysics.Unity"
    ]
}
```

The `switch_assemblies.py` script in `Convert/` writes this file and the reference for you,
for the assemblies it switches.
It also patches fully qualified `UnityEngine.` names and `using` lines inside namespaces,
because a global alias loses to those.
It rewrites `GameObject.CreatePrimitive` and `Terrain.CreateTerrainGameObject` calls,
and `new PhysicsMaterial(` becomes `PhysicsMaterial.Create(`.
Read its report before you use its output anywhere else.

## 4. Move prefabs and scenes

A prefab or scene that holds a Unity physics component must hold the AxlePhysics type instead. In general terms, what has to change:

- Each `Rigidbody`, `BoxCollider`, `MeshCollider`, `SphereCollider`, `CapsuleCollider`,
  `CharacterController`, `WheelCollider` and `TerrainCollider` in the file becomes a
  `MonoBehaviour` of the AxlePhysics type, keeping its file ID and the fields that script has.
- Each hinge, fixed, character, spring or configurable joint becomes the AxlePhysics joint
  of the same name in the same way.
- Each physics material becomes an AxlePhysics `PhysicsMaterial` asset, and references to it follow it.
- Top-level fields the AxlePhysics script does not have are left out and listed in the report.
- Types that are not there yet (`Cloth`, `ArticulationBody`)
  stay as they are and do nothing. You must remove or replace them yourself.

The conversion scripts in `Convert/` are for other projects as well.
They read the script guids from `Package/Unity` in AxlePhysics, unless you give them another folder.
Run each one first without `--write`, read the report, and only then add `--write`.
Do not run them with `--write` on a project you have not backed up.
The full steps are in `Convert/README.md`, and `find_physx.ps1` is a check you can run after a build.

## 5. What happens in a step

AxlePhysics installs itself in Unity's player loop, in the slots Unity's own physics uses:

1. In the EarlyUpdate slot, before `FixedUpdate`: reset the interpolated poses, so scripts in `FixedUpdate` see the true poses.
2. In the FixedUpdate slot, after scripts' `FixedUpdate`: run one simulation step.
3. In the PreUpdate slot, before `Update`: interpolate poses for display; in Update simulation mode this slot runs the step instead.

One step, in order:

1. Pull moved transforms into the world, and apply queued changes (component moves, layer changes).
   Every query and every state read applies queued changes first, so a change you made is visible at once.
2. Apply queued `MovePosition` / `MoveRotation` moves.
3. Step the wheels, then apply queued joint changes.
4. Run the simulation step. Jolt spreads it over its worker threads.
5. Write the new poses back to transforms. Sleeping bodies that fell asleep during the step are written too.
6. Send `OnJointBreak(float)` for a broken joint, then send the messages: `OnCollisionEnter`, `OnCollisionStay`, `OnCollisionExit`,
   `OnTriggerEnter`, `OnTriggerStay`, `OnTriggerExit`.

Messages arrive after the step, on the main thread, while the step's results are already in the transforms.
A handler may destroy or disable anything; the change list stays stable for the whole dispatch.
Calling `Physics.Simulate` from a callback throws:
"Physics.Simulate cannot be called from a collision or trigger callback."

Simulation modes follow Unity's:
`SimulationMode.FixedUpdate` steps after scripts' `FixedUpdate` with `Time.fixedDeltaTime`;
`SimulationMode.Update` steps in the pre-Update slot with `Time.deltaTime`;
`SimulationMode.Script` never steps by itself, and `Physics.Simulate(step)` runs one step manually.

What runs where:

- On worker threads: the simulation step itself, mesh and terrain cooking, and batched queries (section 7).
  Moving transforms are read through Unity's job system before the step.
- On the main thread: writing poses back, single queries, applying your changes, and all messages.

## 6. Differences from PhysX you will notice

- **Create physics materials with `PhysicsMaterial.Create(name)`.**
  `PhysicsMaterial` is a `ScriptableObject`, so Unity wants it created that way.
  `PhysicsMaterial.Create` uses `ScriptableObject.CreateInstance` and sets `name` for you.
  A material made with `new PhysicsMaterial("name")` keeps its name only once it is enabled;
  the constructor stores it because setting `name` in a constructor is illegal.
- **Terrains go through `PhysicsTerrain.Create(data)`.**
  Unity's `Terrain.CreateTerrainGameObject` adds Unity's own terrain collider, which this engine never sees.
  `PhysicsTerrain.Create` removes it and adds an `AxlePhysics.Unity.TerrainCollider` instead.
  It returns the GameObject, switched on.
- **Primitives go through `PhysicsPrimitives.Create(type)`.**
  `GameObject.CreatePrimitive` adds Unity's colliders, which this engine never sees.
  `PhysicsPrimitives.Create` removes them and adds the AxlePhysics collider for that primitive:
  a cube gets a `BoxCollider`, a sphere a `SphereCollider`,
  a capsule or cylinder a `CapsuleCollider`, anything else a `MeshCollider` with the primitive's mesh.
- **Layer overrides work per collider.**
  `Collider.includeLayers`, `excludeLayers` and `layerOverridePriority` override the layer matrix for that collider.
  Excluded layers win over included ones; a layer neither mask mentions falls back to the matrix.
  When two overrides disagree, the higher priority wins; a tie answers "do not collide".
  `Rigidbody.includeLayers` and `Rigidbody.excludeLayers` add to every collider of the body.
  `Physics.IgnoreLayerCollision` and `Physics.GetIgnoreLayerCollision` work as in Unity.
  Changing a layer rule or ignoring a pair also ends contacts that already exist.
- **Some `Physics` settings are stored but have no effect.**
  `defaultContactOffset`, `sleepThreshold`, `defaultMaxDepenetrationVelocity`, `defaultMaxAngularSpeed`,
  `defaultSolverIterations` and `defaultSolverVelocityIterations` read back what you wrote and change nothing.
  `gravity`, `bounceThreshold`, `queriesHitTriggers` and `queriesHitBackfaces` do take effect.
- **Sleep is world-wide.**
  A body's `sleepThreshold` honours only `0` (never sleep);
  any positive value keeps the engine's single world-wide threshold.
  `Sleep()`, `WakeUp()` and `IsSleeping()` work per body.
- **Dynamics settings are read at flush time.**
  Changing a `Rigidbody` value or a `PhysicsMaterial` value marks the body dirty;
  the next query, state read or step applies it.
- **`Physics.BakeMesh` and `Physics.RebuildBroadphaseRegions` do nothing.**
  Cooking happens by itself in the background, and the broadphase needs no rebuilding call.
- **`Collision` objects are reused by default.**
  With `Physics.reuseCollisionCallbacks` on (the default), one shared `Collision` is filled again for every handler.
  Copy what you need inside the handler.
  Turn the setting off to get a new `Collision` per handler.
- **A batched query scale is ignored.** `ClosestPointCommand.scale` is stored and not applied;
  the collider's own scale from its Transform is used instead.

## 7. Many queries at once

Batched queries run a whole batch on the engine's own worker threads and return only when it is done.
`ScheduleBatch` returns a completed handle, so results are readable at once;
nothing is deferred to Unity's job system.
The commands are reached from the workers through a raw pointer pinned for the duration of the run,
hits are staged in reused buffers, and only the final conversion touches managed objects.

Each command type has a `ScheduleBatch` that takes the commands, the results, `minCommandsPerJob`,
and for casts and overlaps a `maxHits`. `ClosestPointCommand.ScheduleBatch` takes no `maxHits`:
its results array holds one point per command.

- `RaycastCommand` to `RaycastHit` results
- `SpherecastCommand` to `RaycastHit` results
- `OverlapSphereCommand` to `ColliderHit` results
- `OverlapCapsuleCommand` to `ColliderHit` results
- `BoxcastCommand`, `CapsulecastCommand`, `OverlapBoxCommand` and `ClosestPointCommand` in `BatchQueries.Shapes.cs`, with the same shape

`QueryParameters` carries `layerMask`, `hitMultipleFaces`, `hitTriggers` and `hitBackfaces` for every command.
`hitMultipleFaces` is honoured by batched rays with `maxHits` above 1: every crossed face is its own hit.

A complete example, with the alias file from section 3:

```csharp
using Unity.Collections;
using UnityEngine;

public sealed class BatchExample : MonoBehaviour
{
    private void Start()
    {
        const int count = 8;
        var commands = new NativeArray<RaycastCommand>(count, Allocator.Temp);
        var results = new NativeArray<RaycastHit>(count, Allocator.Temp); // maxHits is 1 here
        try
        {
            var parameters = new QueryParameters(
                layerMask: Physics.DefaultRaycastLayers,
                hitMultipleFaces: false,
                hitTriggers: QueryTriggerInteraction.UseGlobal,
                hitBackfaces: false);
            for (int i = 0; i < count; i++)
            {
                Vector3 from = transform.position + Vector3.up * (i + 1);
                commands[i] = new RaycastCommand(from, Vector3.down, parameters, 10f);
            }

            RaycastCommand.ScheduleBatch(commands, results, 1);

            for (int i = 0; i < count; i++)
            {
                RaycastHit hit = results[i];
                if (hit.collider == null) continue; // this ray hit nothing
                Debug.Log($"ray {i}: {hit.collider.name} at {hit.distance}");
            }
        }
        finally
        {
            commands.Dispose();
            results.Dispose();
        }
    }
}
```

For casts and overlaps, the results array must hold at least `commands.Length * maxHits` entries.
For `ClosestPointCommand` it must hold at least one entry per command.
In a slot without a hit, `collider` is null.
`ScheduleBatch` completes any `dependsOn` handle you pass before it runs.

## 8. Tips for speed

Only what the code supports:

- **Use layers.**
  `Physics.IgnoreLayerCollision(layer1, layer2)` also ends contacts that already exist,
  and every query takes a `layerMask`.
  Pairs the matrix forbids never meet.
- **Let bodies sleep.**
  A body at rest sleeps by itself and costs no step work.
  Keep a body's `sleepThreshold` at a positive value (the world-wide threshold then applies);
  set it to `0` only for a body that must never sleep.
  Call `WakeUp()` when such a body must move at once.
- **Prefer primitive shapes.**
  `BoxCollider`, `SphereCollider` and `CapsuleCollider` are the engine's primitive shapes;
  a `MeshCollider` is cooked and tested as a mesh.
  A `WheelCollider` has no solid shape and does not take part in contact pairs.
- **Cooking happens in the background.**
  Mesh and terrain shapes are cooked on worker threads and shared per mesh, scale and kind.
  The first use may wait for the cook; after that the shape is reused.
  `Physics.BakeMesh` does nothing, because there is nothing to wait for.
- **Batch repeated queries.**
  Many rays, casts or overlaps are one `ScheduleBatch` call on worker threads (section 7),
  not one call each on the main thread.

## 9. Problems and fixes

Each entry is the exact message, its cause, and its fix.

- **"MeshCollider: mesh 'X' is not readable; enable Read/Write in its import settings."**
  Cause: the mesh has Read/Write disabled in its import settings, so its vertices cannot be copied.
  Fix: enable Read/Write for that mesh. The collider gets no shape.

- **"MeshCollider: mesh 'X' has no triangles."**
  Cause: a non-convex mesh collider whose mesh has no triangles. Fix: give it a mesh with triangles, or use a primitive shape.

- **"MeshCollider: mesh 'X' has N vertices, fewer than 4 for a convex hull."**
  Cause: a convex mesh collider whose mesh has fewer than 4 vertices. Fix: give it a mesh with at least 4 vertices, or use a primitive shape.

- **"MeshCollider: mesh 'X' could not be cooked (convex): ..."** or "(non-convex)".
  Cause: cooking the mesh failed; the text after the colon is the engine's reason.
  Fix: read that reason; often a degenerate mesh. The collider gets no shape.

- **"TerrainCollider: terrain data 'X' could not be cooked: ..."**
  Cause: cooking the terrain failed. Fix: read the reason after the colon. The terrain gets no shape.

- **"X 'Y' is concave and sits on a dynamic Rigidbody; ignoring it."**
  Cause: a concave mesh collider (a `MeshCollider` with `convex` off) or a `TerrainCollider` on a non-kinematic `Rigidbody`.
  Fix: set `convex` on, make the body kinematic, or put the collider on a static object.
  The collider is ignored.

- **"ClosestPoint is not supported for a concave collider on 'X'."**
  Cause: `Collider.ClosestPoint` or `Physics.ClosestPoint` on a concave mesh collider or a `TerrainCollider`.
  Fix: use a convex shape for the query. The point you passed is returned unchanged.

- **"ComputePenetration is not supported for two concave colliders."**
  Cause: `Physics.ComputePenetration` with both colliders concave. Fix: make at least one of them convex. The call returns false.

- **"ComputeSweep cannot move a concave collider."**
  Cause: `Physics.ComputeSweep` with a concave first collider. Fix: make the first collider convex. The call returns false.

- **"CapsuleCollider direction N is not 0, 1 or 2."**
  Cause: a capsule collider whose `direction` was set outside its range (for example by a cast).
  Fix: set it to the X, Y or Z axis. The gizmo is not drawn.

- **"Force contains NaN or Infinity."**
  **"worldPoint contains NaN or Infinity."**, **"relativePoint contains NaN or Infinity."**,
  **"step contains NaN."**, **"force or position contains NaN or Infinity."**,
  **"AddExplosionForce arguments contain NaN or Infinity."**
  Cause: a force, point or step argument held NaN or Infinity.
  Fix: check the values before the call.
  The call does nothing. Where it returns a value, it returns zero.

- **"Physics.Simulate can only be called when simulationMode is Script (current: X)."**
  Cause: `Physics.Simulate` while `simulationMode` is `FixedUpdate` or `Update`.
  Fix: set `Physics.simulationMode = SimulationMode.Script` before calling it,
  or let the engine step by itself.

- **Exception: "Physics.Simulate cannot be called from a collision or trigger callback."**
  Cause: `Physics.Simulate` from inside `OnCollision...` or `OnTrigger...`.
  Fix: step outside the callback, for example in `FixedUpdate` with `simulationMode` set to `Script`.

- **Exception: "maxHits must be at least 1."**
  Cause: a batched query with `maxHits` of 0 or less. Fix: pass at least 1.

- **Exception: "The results array is too small for the commands and maxHits."**
  Cause: for a cast or overlap batch, the results `NativeArray` holds fewer than `commands.Length * maxHits` entries.
  Fix: size it for the commands and `maxHits` you pass.

- **Exception: "The results array is too small for the commands."**
  Cause: for `ClosestPointCommand`, the results `NativeArray<Vector3>` holds fewer entries than there are commands.
  Fix: give it one entry per command.

- **Exception: "Contact index is out of range."**
  Cause: `Collision.GetContact(index)` or `ContactPair.GetContactPoint(index)` with an index outside the contact list.
  Fix: check `Collision.contactCount` or `ContactPair.contactCount` first.

- **Exception: layer argument out of range (from `Physics.IgnoreLayerCollision` / `GetIgnoreLayerCollision`).**
  Cause: a layer number below 0 or above 31. Fix: pass a value in 0..31.

- **A handler with a wrong signature is never called.**
  The message looks like "YourType.YourMethod: expected parameter of type Collision (or a base of it), found ..."
  or "expected ... Collider ...".
  Cause: an `OnCollision...` method with one parameter that is not `Collision` or a base of it,
  or an `OnTrigger...` method with one parameter that is not `Collider` or a base of it.
  Fix: match the parameter type. The method is skipped.

- **Unity logs "Script error: OnCollisionEnter / This message parameter has to be of type: Collision".**
  Cause: Unity checks the method against its own `Collision`. AxlePhysics prevents this by renaming the method in the
  compiled assembly ([details](api-joints-and-contacts.md#compiled-method-names)). The message stays for a method whose
  parameter is a base type such as `object`. Fix: use `Collision` or `Collider` as the parameter type.

- **`SendMessage("OnTriggerEnter", ...)` or reflection does not find the method.**
  Cause: the same renaming. Fix: put the work in a method with another name, and call that one.

- **An exception in a handler is logged with the handler as context, and dispatch continues.**
  Cause: your `OnCollision...` / `OnTrigger...` code threw.
  Fix: read the log; the other handlers still run.

- **A joint over its `breakForce` or `breakTorque` sends `OnJointBreak(float)` once**
  and is then destroyed.
  Cause: the joint's load passed the limit. Fix: raise the limit, or handle the break in `OnJointBreak`.
