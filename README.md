# AxlePhysics

AxlePhysics replaces PhysX in Unity 7 with [Jolt Physics](https://github.com/jrouwe/JoltPhysics) and keeps Unity's API: `Rigidbody`, `BoxCollider`,
`Physics.Raycast`, `OnCollisionEnter` and the rest have the same names and members. Your physics scripts stay almost as they are.

It is an early version. `Cloth`, `ArticulationBody` and 2D physics are missing, and we do not recommend it for a shipping game yet.

## Requirements

- Unity 7 (developed on 7000.0.0b2) with .NET 10 and C# 14
- Windows x64
- A processor with AVX2

IL2CPP and Burst are not verified.

## Install

1. Download `com.axlephysics-<version>.tgz` from [Releases](https://github.com/scippo97sensibleproductions/AxlePhysics/releases).
2. In the Package Manager, choose **Add package from tarball** and pick the file.

Unity reports once that the package has no signature. That is expected.

<details>
<summary>Install from the Git URL instead</summary>

This repository uses SHA-256. Unity can only fetch it when that is your Git default; otherwise it stops with
`fatal: mismatched algorithms: client sha1; server sha256`.

1. Change the default:

   ```powershell
   git config --global init.defaultObjectFormat sha256
   ```

2. In the Package Manager, choose **Add package from git URL** and enter
   `https://github.com/scippo97sensibleproductions/AxlePhysics.git?path=/Package#master`.
3. If the error stays, restart Unity Hub and the Editor.

The setting affects all of your Git work: new repositories use SHA-256, and Git packages from SHA-1 repositories can fail. Everyone who
opens the project needs it, build machines too. To undo it:

```powershell
git config --global --unset init.defaultObjectFormat
```

</details>

## Switch your project

Commit or back up your project first: Unity's own physics stops working after step 1.

1. In **Edit > Project Settings > Physics**, set the GameObject SDK to **None** and restart the Editor.
2. Add a file like this to each assembly that uses physics, with one line per type you use:

   ```csharp
   global using Rigidbody = AxlePhysics.Unity.Rigidbody;
   global using BoxCollider = AxlePhysics.Unity.BoxCollider;
   global using Collision = AxlePhysics.Unity.Collision;
   ```

3. Convert the physics components in your prefabs and scenes.

The scripts in [Convert](Convert/README.md) do steps 2 and 3 for you and show what they would change first.

Your scripts now compile against AxlePhysics without further edits in most cases. The [guide](Package/Documentation~/guide.md) has the
complete alias file, each step in detail and the differences from PhysX.

## What is included

| Area | Types |
|---|---|
| Bodies | `Rigidbody`, `ConstantForce`, `PhysicsMaterial` |
| Colliders | Box, Sphere, Capsule, Mesh, Terrain |
| Movement | `CharacterController`, `WheelCollider` |
| Joints | Fixed, Hinge, Spring, Character, Configurable |
| Messages | `OnCollision…` and `OnTrigger…` Enter, Stay and Exit, `Physics.ContactEvent`, `Physics.ContactModifyEvent` |
| Queries | Rays, shape casts, overlaps, `ClosestPoint`, `ComputePenetration`, batched commands |

The [changelog](Package/CHANGELOG.md) lists the limits of each.

## Benchmarks

Milliseconds per physics step, lower is better. "Gain" is PhysX's time divided by ours.

| Scene | 5800X: PhysX | AxlePhysics | Gain | i7-5930K: PhysX | AxlePhysics | Gain |
|---|--:|--:|--:|--:|--:|--:|
| 10,000 falling boxes | 18.42 | 15.15 | 1.22x | 22.43 | 19.69 | 1.14x |
| 6,000 mixed shapes in a pit | 10.35 | 7.91 | 1.31x | 11.66 | 8.73 | 1.34x |
| 3,000-brick wall | 4.70 | 2.81 | 1.68x | 6.16 | 5.84 | 1.05x |
| 200 towers of 20 boxes | 3.45 | 2.42 | 1.43x | 5.65 | 4.19 | 1.35x |
| Wall hit by 20 heavy balls | 3.72 | 2.72 | 1.37x | 5.73 | 4.52 | 1.27x |
| 500 ragdolls | 4.53 | 1.75 | 2.59x | 7.01 | 3.69 | 1.90x |
| 100 chains of 30 links | 1.01 | 0.95 | 1.06x | 2.38 | 2.40 | 0.99x |
| 1,500 bodies with 12 colliders each | 12.06 | 2.23 | 5.42x | 21.51 | 4.69 | 4.59x |
| 4,000 bodies on a 130,000-triangle mesh | 2.36 | 1.81 | 1.30x | 4.86 | 4.04 | 1.20x |
| 1,000 bullets at thin walls | 0.58 | 0.31 | 1.90x | 1.08 | 0.55 | 1.96x |
| 20,000 rays per step | 11.01 | 7.90 | 1.39x | 19.37 | 12.18 | 1.59x |
| 100,000 batched rays per step | 5.58 | 5.37 | 1.04x | 11.82 | 12.09 | 0.98x |
| 5,000 sphere casts and overlaps per step | 7.00 | 4.62 | 1.52x | 11.46 | 8.30 | 1.38x |
| 3,000 bodies through 1,000 triggers | 2.43 | 1.29 | 1.89x | 5.29 | 3.01 | 1.76x |
| 2,000 kinematic movers pushing 3,000 boxes | 6.60 | 5.91 | 1.12x | 11.52 | 8.28 | 1.39x |
| 30,000 falling boxes | 59.46 | 37.10 | 1.60x | 94.30 | 65.47 | 1.44x |

Both engines ran the same code with ordinary GameObjects and Unity's default settings, in release players on Unity 7000.0.0b2, on 1 January 2027.
The times include copying Transforms and sending messages, and leave out rendering. For the ray and cast scenes they are the time of the
scripts that run the queries. Each scene ran three times. Results vary by 10 to 20% between runs, so treat a gain below 1.2x as a tie.

These are our own stress scenes, run just before 0.1.0 took in Jolt's latest changes. Measure your game before you decide.

## Documentation

- [Guide](Package/Documentation~/guide.md): switch a project, use the API, solve problems
- Reference: [bodies and queries](Package/Documentation~/api-bodies-and-queries.md), [joints and contacts](Package/Documentation~/api-joints-and-contacts.md)
- [Architecture](Package/Documentation~/architecture.md): how the package is built
- [Why we forked Jolt](Package/Documentation~/jolt-fork.md): what we changed and why

## Develop

Run the engine tests with the .NET 10 SDK, outside Unity:

```powershell
./check.ps1 -Slice all
```

Add `-UnityTests` to test the Unity layer and `-Unity` to compile it. Both need an installed Unity 7 Editor; set `UnityManaged` to its
`Data/Managed/UnityEngine` folder if it is not 7000.0.0b2.

Jolt updates itself. [Our fork](https://github.com/scippo97sensibleproductions/JoltPhysics) follows Jolt's `master` every week, and a daily job here takes
the result if it passes the engine tests and is not slower. The Unity layer is not tested there, so try your game after an update.

See [Contributing](CONTRIBUTING.md) before you send a change.

## Credits and license

The physics is [Jolt Physics](https://github.com/jrouwe/JoltPhysics) by Jorrit Rouwe, reached through Evergine's
[JoltPhysics.NET](https://github.com/EvergineTeam/JoltPhysics.NET). To call Jolt's own API from Unity instead, see
[JoltPhysicsUnity](https://github.com/seep/JoltPhysicsUnity). AxlePhysics is not affiliated with Unity Technologies, Jolt or Evergine.

AxlePhysics was built with heavy use of local AI models (Mistral Nemochonk Nano 5 Preview, MXFP4). The author and peers reviewed its architecture.

[MIT license](LICENSE.md). Third-party parts keep their own: [Third Party Notices](Package/Third%20Party%20Notices.md).
