# Converting a project to AxlePhysics

These scripts help you move a Unity project from Unity's built-in physics to AxlePhysics. They read your project and write changes only when you tell them to.

## What each script does

`switch_assemblies.py` points your scripts at AxlePhysics. For every assembly whose code names a physics type, it writes an alias file (`AxlePhysicsTypes.cs`) that makes names like `Rigidbody` and `BoxCollider` mean the AxlePhysics types, adds `AxlePhysics.Unity` to the assembly definition, and fixes the few places an alias cannot reach: fully qualified `UnityEngine.` names, `using` lines inside a namespace, `GameObject.CreatePrimitive` and `Terrain.CreateTerrainGameObject`.

`convert_physics.py` rewrites prefabs, scenes and assets. Rigidbody, collider, joint, CharacterController, WheelCollider and TerrainCollider components become AxlePhysics MonoBehaviours that keep their file IDs and values. Physics materials become `.asset` files and references to them are updated. Nothing else in the files changes. Top-level fields the AxlePhysics script does not have are left out and listed in its report.

`find_physx.ps1` is a check you can run after a build. It lists compiled DLLs that still refer to Unity's own physics types.

`make_metas.py` is for this package itself, not for the project you are converting.

## Order

1. Install AxlePhysics in the project.
2. Commit or stash your work, so you have a clean state to undo to.
3. Run `switch_assemblies.py` on the project. Use `--skip` or project rules to leave out assemblies that should stay on Unity's physics for now.
4. Run `convert_physics.py` on `Assets` (and `Packages` if you keep assets there), with `--scripts` pointing at `Package/Unity` in AxlePhysics.
5. Compile the project, then run `find_physx.ps1` on the built DLLs to see what still uses Unity's physics.

## Dry run first

Both scripts print what they would change and write nothing without `--write`. Run each one without `--write` first, read the report, and only then add `--write`.

```
python switch_assemblies.py "C:/Path/To/Project"
python switch_assemblies.py "C:/Path/To/Project" --write

python convert_physics.py --scripts "C:/Path/To/AxlePhysics/Package/Unity" "C:/Path/To/Project/Assets"
python convert_physics.py --scripts "C:/Path/To/AxlePhysics/Package/Unity" --write "C:/Path/To/Project/Assets"
```

`switch_assemblies.py` also accepts `--out <folder>` instead of `--write`, to write the changed files into a copy for a trial compile. `--skip <regex>` leaves out assemblies whose name matches the regular expression. `convert_physics.py` reports skipped binary files and prefab overrides of fields it drops.

## Project rules

If a project needs more than the common steps, put them in a JSON file and pass it with `--project-rules <file>` to `switch_assemblies.py`. The file has up to five keys:

- `skipAssemblies`: a list of regular expressions for assembly names to leave alone.
- `patches`: a list of `{ "file", "find", "replace" }`. `file` is the end of the path of one source file, `find` is a regular expression, and `replace` is the text that takes its place. If the text is not found in the file, the script stops with an error that names the file.
- `aliases`: extra lines added to every alias file it writes.
- `defineConstraints`: symbols added to the constraints of every switched assembly definition.
- `compilerOptions`: lines added to the `csc.rsp` of every switched assembly.

Without `--project-rules` the scripts do only what every project needs.

## Undo with git

Run `git status` first and make sure only the conversion changes are there. Then `git checkout -- .` and `git clean -fd` throw away all changes and new files. Or commit before running the scripts and `git reset --hard` later. Check the report for the list of new files, because `git clean` also removes anything else you had not committed.

## Done by hand

- In Unity: **Edit > Project Settings > Physics**, set the GameObject SDK to **None**, then restart the Editor.
- Replace or remove components the converter cannot handle (Cloth, ArticulationBody) and check the fields its report lists as left out.
- Check the files `switch_assemblies.py` changed in place (patched files it lists) and make sure the new code is what you expect.
- Write project rules for third-party packages that call Unity physics directly, where they need it.
- Compile in Unity and fix the errors that remain.
