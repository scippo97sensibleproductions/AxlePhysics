# Contributing to AxlePhysics

This page is for people who want to report a problem or change AxlePhysics. Issues and pull requests are welcome.

## Terms for contributions

AxlePhysics is under the [MIT license](LICENSE.md), and so is every contribution. By sending one you confirm that you wrote it, or have the
right to give it under that license. You keep the copyright in your contribution.

## Before you send a change

Run the three checks from the repository folder. You need the .NET 10 SDK and Git; the last two also need an installed Unity 7 Editor,
because they use its libraries:

```powershell
./check.ps1 -Slice all
./check.ps1 -Slice unity-tests -UnityTests
./check.ps1 -Slice unity -Unity
```

- **Add a test for each fix.** A fix without a test is not done.
- **No class over about 800 lines.** Split a growing class into a plain part class or a sibling component instead.
- **Core never mentions Unity.** `Package/Core` stays free of Unity types, so the engine can be tested without the Editor.
- **Never edit `Package/Native` by hand.** It is generated; `./update-jolt.ps1` replaces it when Jolt is updated.
- **No allocations per step.** The stepping code does not allocate.
- **Compare behaviour with Unity's documentation.** Check the documentation, not your memory of how Unity behaves.
- **Add a changelog line.** Anything a user of the package notices goes in [Package/CHANGELOG.md](Package/CHANGELOG.md).

The [architecture document](Package/Documentation~/architecture.md) describes how the package is built and where a change belongs.
