# Why AxlePhysics uses a fork of Jolt

AxlePhysics builds `JoltC.dll` from [our fork of Jolt Physics](https://github.com/scippo97sensibleproductions/JoltPhysics), branch `axle`. It is Jolt's own `master` plus six changes for speed and two small ones.
**We forked for speed only.** The package works on unmodified Jolt as well: every engine and Unity-layer test passes with Jolt 5.7.0 as released. Nothing here fixes a defect in Jolt, and none of it is needed to get a feature.

We forked because the goal of this package is to be faster than Unity's built-in PhysX in every scene we measure, and with unmodified Jolt it was not.
What was left to gain sits inside Jolt's own loops: in the contact solver, in the tree that rays walk through, and in locks and counters that all threads share. Code outside Jolt cannot reach those.
We first did what could be done outside: compiling with AVX2 and Clang, fewer calls between C# and C++, work spread over threads.

## What it gains

The same player, with the library of each stage, on an Intel i7-5930K (6 cores). Milliseconds per physics step, middle of two runs; less is better. PhysX was measured the same day, in three runs.

| Scene | PhysX | Unmodified Jolt | Our fork | Fork against unmodified |
|---|---|---|---|---|
| 10,000 falling boxes | 22.4 | 28.8 | 20.9 | 27% less |
| 30,000 falling boxes | 94.3 | 106.7 | 70.1 | 34% less |
| 6,000 mixed shapes in a pit | 11.7 | 11.6 | 9.1 | 22% less |
| 3,000-brick wall | 6.2 | 7.9 | 6.0 | 24% less |
| Wall hit by 20 heavy balls | 5.7 | 6.4 | 4.8 | 26% less |
| 20,000 rays | 19.4 | 19.8 | 12.8 | 35% less |
| 100,000 batched rays | 11.8 | 23.3 | 12.4 | 47% less |
| 5,000 sphere casts and overlaps | 11.5 | 15.6 | 8.7 | 45% less |
| 3,000 bodies through 1,000 triggers | 5.3 | 4.0 | 3.2 | 20% less |

The other seven scenes (towers, ragdolls, chains, many colliders per body, a large mesh, bullets, kinematic movers) differ by less than 10% either way, which is the noise of this measurement.
Unmodified Jolt was behind PhysX in seven of the nine scenes above. The fork is behind in one, batched rays, by about the noise; on a Ryzen 7 5800X it is ahead there too.

Which change brings what: the shared lock and the shape counter (3 and 5) took batched rays from 23 to about 16 ms. The sphere against a box (6) took sphere casts from about 16 to 10 ms. The ray search (4) took single rays from 20 to 13 ms.
For piles and walls, solving eight at a time and the marks (2 and 1) brought 5 to 15%, and copying and sorting the contacts in blocks (also 2) another 15 to 25%.

## The changes

Each one is a commit in the fork: `git log --no-merges upstream/master..axle`.

### 1. Marked bodies skip the contact listener and the shape filter

- **Problem:** Jolt asks the application about every lasting contact in every step, and about every pair of shapes. For us each question is a call from C++ into C#. A large pile has tens of thousands of them per step, nearly all with the same answer: nobody listens, default surface, no special rules.
- **Change:** two bits in a body's user data. When both bodies carry the bit, Jolt does not ask.
- **Why not in our layer:** the cost is the call itself. Only the caller can leave it out.
- **Files:** `Body.h`, `ContactConstraintManager.cpp`, `PhysicsSystem.cpp`. On our side: `Package/Core/BodyMarks.cs`.

### 2. Contacts are solved eight at a time

- **Problem:** Jolt solves one contact after another. Walls and piles are one big connected island, and that solving is most of the step. Much of the rest was copying contacts and sorting them on a single thread.
- **Change:** the contacts of a large island that share no moving body are packed in blocks of eight, and AVX2 solves a block at once: speeds as well as positions. Contacts are sorted in small records instead of through pointers.
- **Why not in our layer:** it is the inner loop of the solver, on data that Jolt never hands out.
- **Check:** compared with Jolt's own solver on the same contacts, speeds differ by at most 0.000011 and positions by at most 0.011 mm. The order of solving differs, so a tower that falls may fall differently.
- **Files:** `ContactConstraintsWide.inl` (new), `ContactConstraintManager`, `LargeIslandSplitter`, `PhysicsSystem.cpp`. This is the largest change, and the one most likely to conflict with a new Jolt.

### 3. Queries of different threads no longer share one lock

- **Problem:** every ray takes the same shared lock. Nobody waits for it, but all threads write to the same piece of memory, and passing that around cost more than the ray.
- **Change:** each thread reads through its own lock. A writer, which is rare, takes them all.
- **Why not in our layer:** the lock is a private member of Jolt's broad phase, and every query goes through it.
- **Files:** `BroadPhaseQuadTree.h`.

### 4. Rays search the nearest object first

- **Problem:** one walk through the tree serves all kinds of query. Rays pay for generality they do not use.
- **Change:** a walk for rays only. The direction of the ray decides which sides of a box matter, and the nearest box is visited next. Very large objects, such as the ground, sit at the top of the tree and do not inflate the boxes around small ones.
- **Why not in our layer:** the tree is private to Jolt. A second tree of our own would have to be kept up to date in every step.
- **Check:** 20,000 rays give the same hits. The walk alone takes less than half the time for rays that go down, and about half for level ones.
- **Files:** `QuadTree.cpp`.

### 5. Rays do not count references to shapes

- **Problem:** for every object near a ray, Jolt adds one to a counter on its shape and takes it off again. Objects share shapes, so all threads fight over the same counter.
- **Change:** the lock on the body, which is held anyway, keeps the shape alive.
- **Why not in our layer:** it happens between two steps inside one ray query.
- **Files:** `NarrowPhaseQuery.cpp`.

### 6. A sphere against a box is solved directly

- **Problem:** Jolt uses a general, iterative method for this pair, in casts, overlaps and contacts.
- **Change:** a closed formula for the common cases. The rest still goes to Jolt's own method.
- **Why not in our layer:** Jolt lets an application register its own function per pair of shapes, but only from C++; from C# each pair would again cost a call.
- **Files:** `SphereVsBox.h` (new), `ConvexShape`.

### Two small ones, not for speed

- **Too little memory for a step makes it slower, not a crash.** Jolt ends the program when a step needs more temporary memory than it was given. In the fork it takes the rest from the system. Jolt has such an allocator, but the C layer cannot create it. File: `TempAllocator.h`.
- **The old form of one function.** Jolt's `master` changed `BroadPhaseQuery::CastRay`, and the released C layer still calls the old form. It goes as soon as the C layer has a new release. File: `BroadPhaseQuery.h`.

## What the fork costs

- **Updates can conflict.** When a new Jolt touches the same lines, a person has to merge it. Until then the package stays on the previous version and keeps working. Changes 2 and 4 are the likely cases.
- **Less tested than Jolt itself.** Jolt runs in large commercial games; our changes have our tests and benchmarks. If you see odd behaviour in piles or rays, tell us first, not Jolt.
- **AVX2 and Windows x64 only,** in single precision.

A change that stops being worth it goes. When Jolt gets as fast by itself, or offers a way to do the same from outside, we drop ours.

## How updates work

Two jobs on GitHub do it, one after the other.

**The fork follows Jolt, every week.** Its workflow `axle-update.yml` merges Jolt's `master` into `axle`, up to the newest commit that merges without conflicts, builds, passes our engine tests and is not slower.
If a commit does not work, `axle` stops right before it, and an issue in the fork names it for a person to merge.

**This package follows the fork, every day.** `.github/workflows/jolt-update.yml` does nothing unless `axle` has a new commit or the C layer has a new release. Then it:

1. builds the library and runs the engine tests,
2. times it against the version in use, and stops if it is slower,
3. commits it to `master`, and publishes a release unless the package holds other changes that were never released.

If a step fails, nothing changes and an issue here says why. `Package/Native/VERSION.json` names the Jolt version and the commit of the fork that each library was built from.

Jolt Physics is the work of Jorrit Rouwe and its contributors, under the MIT license. Thank you.
