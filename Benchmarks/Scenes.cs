using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Numerics;
using System.Threading;

namespace AxlePhysics.Benchmarks;

public sealed class SceneResult
{
    public string Name;
    public int Bodies;
    public int Steps;
    public double MeasuredSeconds;
    public double MedianMs;
    public double P95Ms;
    public double P99Ms;
    public double WorstMs;
    public double BytesPerStep;
    public bool Passed;
    public string Detail;
}

public static class SceneTiming
{
    public const int WarmupSteps = 60;

    public static SceneResult Measure(string name, int bodies, int steps, Action step,
        Func<(bool Passed, string Message)> check)
    {
        for (int i = 0; i < WarmupSteps; i++) step();
        var samples = new List<double>(4096);
        long totalBytes = 0;
        long start = Stopwatch.GetTimestamp();
        // A fixed number of steps, not a time: a faster engine must not get further into the scene, where the work differs.
        for (int i = 0; i < steps; i++)
        {
            long allocBefore = GC.GetTotalAllocatedBytes();
            long t0 = Stopwatch.GetTimestamp();
            step();
            long t1 = Stopwatch.GetTimestamp();
            long allocAfter = GC.GetTotalAllocatedBytes();
            samples.Add((t1 - t0) * 1000.0 / Stopwatch.Frequency);
            totalBytes += allocAfter - allocBefore;
        }
        double elapsed = (Stopwatch.GetTimestamp() - start) / (double)Stopwatch.Frequency;
        samples.Sort();
        bool passed;
        string message;
        try
        {
            (passed, message) = check();
        }
        catch (Exception ex)
        {
            passed = false;
            message = $"check threw {ex.GetType().Name}: {ex.Message}";
        }
        return new SceneResult
        {
            Name = name,
            Bodies = bodies,
            Steps = samples.Count,
            MeasuredSeconds = elapsed,
            MedianMs = Percentile(samples, 0.5),
            P95Ms = Percentile(samples, 0.95),
            P99Ms = Percentile(samples, 0.99),
            WorstMs = samples[^1],
            BytesPerStep = (double)totalBytes / samples.Count,
            Passed = passed,
            Detail = message,
        };
    }

    static double Percentile(List<double> sorted, double p)
    {
        int rank = (int)Math.Ceiling(p * sorted.Count) - 1;
        if (rank < 0) rank = 0;
        if (rank >= sorted.Count) rank = sorted.Count - 1;
        return sorted[rank];
    }
}

internal static class SceneBuild
{
    public const float Dt = 1f / 60f;

    public static ColliderId NewCollider(PhysicsWorld world) => world.Colliders.Allocate(SurfaceMaterial.Default);

    public static BodyId Add(PhysicsWorld world, IntPtr shape, Vector3 position, BodyKind kind, ColliderId collider,
        float friction = 0.6f, bool allowSleep = true, Quaternion? rotation = null, Vector3 velocity = default)
    {
        BodyDesc d = BodyDesc.Default;
        d.Shape = shape;
        d.Kind = kind;
        d.Pose = new Pose(position, rotation ?? Quaternion.Identity);
        d.Friction = friction;
        d.AllowSleep = allowSleep;
        d.Velocity = velocity;
        return world.Bodies.Create(in d, IntPtr.Zero, new[] { collider });
    }

    public static Vector3 WorldPoint(PhysicsWorld world, BodyId body, Vector3 local)
    {
        Pose p = world.Bodies.GetPose(body);
        return p.Position + Vector3.Transform(local, p.Rotation);
    }

    public static BodyId[] BuildPile(PhysicsWorld world, List<IntPtr> shapes, out BodyId floorBody)
    {
        IntPtr floorShape = PrimitiveShapes.Box(new Vector3(100f, 1f, 100f));
        shapes.Add(floorShape);
        floorBody = Add(world, floorShape, new Vector3(0f, -0.5f, 0f), BodyKind.Static, NewCollider(world));
        IntPtr boxShape = PrimitiveShapes.Box(new Vector3(1f, 1f, 1f));
        shapes.Add(boxShape);
        var boxes = new BodyId[2000];
        int n = 0;
        for (int layer = 0; layer < 5; layer++)
            for (int z = 0; z < 20; z++)
                for (int x = 0; x < 20; x++)
                {
                    Vector3 at = new(-10f + x * 1.02f, 3f + layer * 1.5f, -10f + z * 1.02f);
                    boxes[n++] = Add(world, boxShape, at, BodyKind.Dynamic, NewCollider(world));
                }
        return boxes;
    }

    public static void Settle(PhysicsWorld world, int steps)
    {
        for (int i = 0; i < steps; i++) world.Step(Dt);
    }
}

public static class PileScene
{
    public const string Name = "pile";

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            BodyId[] boxes = SceneBuild.BuildPile(world, shapes, out _);
            return SceneTiming.Measure(Name, world.Bodies.Count, steps, () => world.Step(SceneBuild.Dt), () =>
            {
                if (world.Bodies.Count != boxes.Length + 1)
                    return (false, $"expected {boxes.Length + 1} bodies, found {world.Bodies.Count}");
                float minY = float.MaxValue;
                int below = 0;
                for (int i = 0; i < boxes.Length; i++)
                {
                    float y = world.Bodies.GetPose(boxes[i]).Position.Y;
                    if (y < minY) minY = y;
                    if (y <= 0f) below++;
                }
                if (below > 0) return (false, $"{below} boxes at or below the floor plane (min y {minY:0.###} m)");
                return (true, $"all {boxes.Length} boxes above the floor (min y {minY:0.###} m)");
            });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

/// <summary>Thousands of bodies that all touch: one large island, so the time is nearly all contact solving.</summary>
public static class LargeIslandScenes
{
    public static SceneResult Wall(int steps, int workers)
    {
        var at = new List<Vector3>();
        for (int y = 0; y < 50; y++) for (int x = 0; x < 60; x++) at.Add(new Vector3(x * 1.01f + (y % 2) * 0.5f - 30f, 0.25f + y * 0.5f, 0f));
        return Run("wall", at, new Vector3(1f, 0.5f, 0.5f), steps, workers);
    }

    public static SceneResult Boxes(int steps, int workers)
    {
        var at = new List<Vector3>();
        for (int y = 0; y < 16; y++) for (int z = 0; z < 25; z++) for (int x = 0; x < 25; x++) at.Add(new Vector3(x - 12f + (y % 2) * 0.3f, 0.5f + y, z - 12f + (y % 2) * 0.3f));
        return Run("boxes-10000", at, Vector3.One, steps, workers);
    }

    static SceneResult Run(string name, List<Vector3> at, Vector3 size, int steps, int workers)
    {
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers, MaxBodies = 20000, MaxBodyPairs = 262144, MaxContacts = 131072, TempBytes = 256 << 20 });
        IntPtr floor = PrimitiveShapes.Box(new Vector3(200f, 1f, 200f)), box = PrimitiveShapes.Box(size);
        try
        {
            SceneBuild.Add(world, floor, new Vector3(0f, -0.5f, 0f), BodyKind.Static, SceneBuild.NewCollider(world));
            var bodies = new List<BodyId>();
            foreach (Vector3 p in at) bodies.Add(SceneBuild.Add(world, box, p, BodyKind.Dynamic, SceneBuild.NewCollider(world)));
            return SceneTiming.Measure(name, world.Bodies.Count, steps, () => world.Step(SceneBuild.Dt), () =>
            {
                float sum = 0f, lowest = float.MaxValue;
                foreach (BodyId body in bodies) { float y = world.Bodies.GetPose(body).Position.Y; sum += y; lowest = Math.Min(lowest, y); }
                return (lowest > 0f, $"mean height {sum / bodies.Count:0.000} m, lowest {lowest:0.000} m");
            });
        }
        finally { world.Dispose(); ShapeTools.Release(floor); ShapeTools.Release(box); }
    }
}

public static class SleepersScene
{
    public const string Name = "sleepers";
    const int SleeperCount = 500, MoverCount = 50;

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            IntPtr floorShape = PrimitiveShapes.Box(new Vector3(100f, 1f, 100f));
            shapes.Add(floorShape);
            SceneBuild.Add(world, floorShape, new Vector3(0f, -0.5f, 0f), BodyKind.Static, SceneBuild.NewCollider(world));
            IntPtr boxShape = PrimitiveShapes.Box(Vector3.One);
            shapes.Add(boxShape);
            var sleepers = new BodyId[SleeperCount];
            for (int i = 0; i < SleeperCount; i++)
            {
                int col = i % 25, row = i / 25;
                Vector3 at = new(-40f + col * 1.5f, 0.5f, -15f + row * 1.5f);
                sleepers[i] = SceneBuild.Add(world, boxShape, at, BodyKind.Dynamic, SceneBuild.NewCollider(world));
                world.Bodies.Sleep(sleepers[i]);
            }
            var movers = new BodyId[MoverCount];
            var moveStart = new Vector3[MoverCount];
            for (int i = 0; i < MoverCount; i++)
            {
                int col = i % 10, row = i / 10;
                Vector3 at = new(5f + col * 1.5f, 300f, -10f + row * 1.5f);
                moveStart[i] = at;
                movers[i] = SceneBuild.Add(world, boxShape, at, BodyKind.Dynamic, SceneBuild.NewCollider(world),
                    allowSleep: false, velocity: new Vector3(3f, 0f, (col - 4.5f) * 0.5f));
            }
            return SceneTiming.Measure(Name, world.Bodies.Count, steps, () => world.Step(SceneBuild.Dt), () =>
            {
                int asleep = 0, awakeMovers = 0;
                float minMove = float.MaxValue;
                for (int i = 0; i < sleepers.Length; i++)
                    if (!world.Bodies.IsAwake(sleepers[i])) asleep++;
                for (int i = 0; i < movers.Length; i++)
                {
                    if (world.Bodies.IsAwake(movers[i])) awakeMovers++;
                    float moved = Vector3.Distance(world.Bodies.GetPose(movers[i]).Position, moveStart[i]);
                    if (moved < minMove) minMove = moved;
                }
                if (asleep != sleepers.Length) return (false, $"{asleep} of {sleepers.Length} sleepers are asleep");
                if (awakeMovers != movers.Length) return (false, $"{awakeMovers} of {movers.Length} movers are awake");
                if (minMove < 1f) return (false, $"a mover moved only {minMove:0.###} m");
                return (true, $"{asleep} sleepers asleep, {awakeMovers} movers awake (moved at least {minMove:0.#} m)");
            });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class RagdollScene
{
    public const string Name = "ragdolls";
    const int Chains = 20, Links = 15;
    const float LinkLength = 1f;
    static readonly JointAxisDesc Locked = new(JointAxisMode.Locked, 0f, 0f, default);
    static readonly JointAxisDesc Free = new(JointAxisMode.Free, 0f, 0f, default);

    static JointDesc ChainJoint()
    {
        JointDesc d = default;
        d.X = Locked; d.Y = Locked; d.Z = Locked;
        d.TwistX = Free; d.SwingY = Free; d.SwingZ = Free;
        d.BodiesCollide = false;
        return d;
    }

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            IntPtr floorShape = PrimitiveShapes.Box(new Vector3(80f, 1f, 80f));
            shapes.Add(floorShape);
            SceneBuild.Add(world, floorShape, new Vector3(0f, -25.5f, 0f), BodyKind.Static, SceneBuild.NewCollider(world));
            IntPtr capsule = PrimitiveShapes.Capsule(LinkLength, 0.25f, 1);
            shapes.Add(capsule);
            var anchors = new Vector3[Chains];
            var bodies = new BodyId[Chains * Links];
            for (int c = 0; c < Chains; c++)
            {
                float gx = (c % 5 - 2) * 4f;
                float gz = (c / 5 - 1.5f) * 4f;
                Vector3 anchor = new(gx, 10f, gz);
                anchors[c] = anchor;
                for (int k = 0; k < Links; k++)
                {
                    Vector3 center = anchor - new Vector3(0f, LinkLength * 0.5f + k * LinkLength, 0f);
                    Vector3 velocity = new((k % 3 - 1) * 1.5f, 0f, ((k % 5) - 2) * 0.4f);
                    bodies[c * Links + k] = SceneBuild.Add(world, capsule, center, BodyKind.Dynamic,
                        SceneBuild.NewCollider(world), velocity: velocity);
                }
                JointDesc top = ChainJoint();
                top.BodyA = BodyId.None;
                top.BodyB = bodies[c * Links];
                top.FrameA = new Pose(anchor, Quaternion.Identity);
                top.FrameB = new Pose(new Vector3(0f, LinkLength * 0.5f, 0f), Quaternion.Identity);
                world.Joints.Create(in top);
                for (int k = 1; k < Links; k++)
                {
                    JointDesc joint = ChainJoint();
                    joint.BodyA = bodies[c * Links + k - 1];
                    joint.BodyB = bodies[c * Links + k];
                    joint.FrameA = new Pose(new Vector3(0f, -LinkLength * 0.5f, 0f), Quaternion.Identity);
                    joint.FrameB = new Pose(new Vector3(0f, LinkLength * 0.5f, 0f), Quaternion.Identity);
                    world.Joints.Create(in joint);
                }
            }
            int expectedJoints = Chains * Links;
            return SceneTiming.Measure(Name, world.Bodies.Count, steps, () => world.Step(SceneBuild.Dt), () =>
            {
                if (world.Joints.Count != expectedJoints)
                    return (false, $"expected {expectedJoints} joints, found {world.Joints.Count}");
                float maxGap = 0f;
                for (int c = 0; c < Chains; c++)
                {
                    int baseIndex = c * Links;
                    Vector3 topPoint = SceneBuild.WorldPoint(world, bodies[baseIndex], new Vector3(0f, LinkLength * 0.5f, 0f));
                    float gap = Vector3.Distance(topPoint, anchors[c]);
                    if (gap > maxGap) maxGap = gap;
                    for (int k = 1; k < Links; k++)
                    {
                        Vector3 upper = SceneBuild.WorldPoint(world, bodies[baseIndex + k - 1], new Vector3(0f, -LinkLength * 0.5f, 0f));
                        Vector3 lower = SceneBuild.WorldPoint(world, bodies[baseIndex + k], new Vector3(0f, LinkLength * 0.5f, 0f));
                        gap = Vector3.Distance(upper, lower);
                        if (gap > maxGap) maxGap = gap;
                    }
                }
                if (maxGap > 0.25f) return (false, $"a chain joint separated by {maxGap:0.###} m");
                return (true, $"{Chains} chains of {Links} capsules, {expectedJoints} joints hold (max gap {maxGap:0.####} m)");
            });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class HeightfieldScene
{
    public const string Name = "heightfield";
    const int Samples = 201, Boxes = 200;
    const float Extent = 200f, HeightRange = 80f;

    // A valley running along Z: high at x = 0 and x = 200, lowest at x = 100.
    static float Normalized(float x)
    {
        float t = (x - Extent * 0.5f) / (Extent * 0.5f);
        return 0.1f + 0.8f * t * t;
    }

    static float Surface(float x) => Normalized(x) * HeightRange;

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            float[] heights = new float[Samples * Samples];
            for (int z = 0; z < Samples; z++)
                for (int x = 0; x < Samples; x++)
                    heights[z * Samples + x] = Normalized(x * (Extent / (Samples - 1)));
            IntPtr terrain = TerrainShapes.Ground(heights, Samples, new Vector3(Extent, HeightRange, Extent));
            shapes.Add(terrain);
            SurfaceMaterial sliding = new(0.2f, 0.2f, 0f, CombineMode.Average, CombineMode.Average);
            SceneBuild.Add(world, terrain, Vector3.Zero, BodyKind.Static, world.Colliders.Allocate(sliding), friction: 0.2f);
            IntPtr boxShape = PrimitiveShapes.Box(Vector3.One);
            shapes.Add(boxShape);
            var boxes = new BodyId[Boxes];
            var startX = new float[Boxes];
            for (int i = 0; i < Boxes; i++)
            {
                float x = 30f + (i % 20) * 2f;
                float z = 10f + (i / 20) * 18f;
                startX[i] = x;
                Vector3 at = new(x, Surface(x) + 0.55f, z);
                boxes[i] = SceneBuild.Add(world, boxShape, at, BodyKind.Dynamic, world.Colliders.Allocate(sliding), friction: 0.2f);
            }
            return SceneTiming.Measure(Name, world.Bodies.Count, steps, () => world.Step(SceneBuild.Dt), () =>
            {
                if (world.Bodies.Count != Boxes + 1)
                    return (false, $"expected {Boxes + 1} bodies, found {world.Bodies.Count}");
                float minSlide = float.MaxValue, minClearance = float.MaxValue;
                int under = 0;
                for (int i = 0; i < Boxes; i++)
                {
                    Pose p = world.Bodies.GetPose(boxes[i]);
                    float slide = p.Position.X - startX[i];
                    if (slide < minSlide) minSlide = slide;
                    float clearance = p.Position.Y - Surface(p.Position.X);
                    if (clearance < minClearance) minClearance = clearance;
                    if (clearance <= 0.1f) under++;
                }
                if (under > 0) return (false, $"{under} boxes went under the terrain (min clearance {minClearance:0.###} m)");
                if (minSlide < 1f) return (false, $"a box slid only {minSlide:0.###} m downhill");
                return (true, $"all {Boxes} boxes slid downhill at least {minSlide:0.#} m, min clearance {minClearance:0.###} m");
            });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class RaysScene
{
    public const string Name = "rays";
    public const int RayCount = 10000;
    const int SettleSteps = 45;

    internal static void MakeRays(Vector3[] origins, Vector3[] dirs)
    {
        var rng = new Random(12345);
        for (int i = 0; i < origins.Length; i++)
        {
            float x = (float)(rng.NextDouble() * 24.0 - 12.0);
            float z = (float)(rng.NextDouble() * 24.0 - 12.0);
            float tiltX = (float)(rng.NextDouble() * 0.16 - 0.08);
            float tiltZ = (float)(rng.NextDouble() * 0.16 - 0.08);
            origins[i] = new Vector3(x, 30f, z);
            dirs[i] = Vector3.Normalize(new Vector3(tiltX, -1f, tiltZ));
        }
    }

    static int CastSingle(PhysicsWorld world, Vector3[] origins, Vector3[] dirs, BodyId floor, out int boxHits)
    {
        QueryFilter filter = QueryFilter.Everything;
        int hits = 0;
        boxHits = 0;
        for (int i = 0; i < origins.Length; i++)
        {
            if (RayQueries.Raycast(world.Context, origins[i], dirs[i], 100f, filter, out RayHit hit))
            {
                hits++;
                if (hit.Body != floor) boxHits++;
            }
        }
        return hits;
    }

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            SceneBuild.BuildPile(world, shapes, out BodyId floor);
            SceneBuild.Settle(world, SettleSteps);
            var origins = new Vector3[RayCount];
            var dirs = new Vector3[RayCount];
            MakeRays(origins, dirs);
            return SceneTiming.Measure(Name, world.Bodies.Count, steps,
                () => CastSingle(world, origins, dirs, floor, out _), () =>
                {
                    int hits = CastSingle(world, origins, dirs, floor, out int boxHits);
                    if (hits != RayCount) return (false, $"{hits} of {RayCount} rays hit");
                    if (boxHits <= 0) return (false, "no ray hit a pile box");
                    return (true, $"{hits} rays hit every step, {boxHits} on pile boxes");
                });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class RaysParallelScene
{
    public const string Name = "rays-parallel";
    const int SettleSteps = 45;

    sealed class ParallelRayCounter
    {
        readonly PhysicsWorld _world;
        readonly Vector3[] _origins, _dirs;
        readonly ParallelRanges _ranges;
        readonly Action<int, int> _castRange;
        int _hits;

        public ParallelRayCounter(PhysicsWorld world, Vector3[] origins, Vector3[] dirs, int workers)
        {
            _world = world;
            _origins = origins;
            _dirs = dirs;
            _ranges = new ParallelRanges(workers);
            _castRange = CastRange;
        }

        public int Hits => Volatile.Read(ref _hits);

        public void Run()
        {
            Volatile.Write(ref _hits, 0);
            _ranges.Run(_origins.Length, 200, _castRange);
        }

        void CastRange(int from, int to)
        {
            QueryFilter filter = QueryFilter.Everything;
            int local = 0;
            for (int i = from; i < to; i++)
            {
                if (RayQueries.Raycast(_world.Context, _origins[i], _dirs[i], 100f, filter, out RayHit _)) local++;
            }
            Interlocked.Add(ref _hits, local);
        }
    }

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            SceneBuild.BuildPile(world, shapes, out _);
            SceneBuild.Settle(world, SettleSteps);
            var origins = new Vector3[RaysScene.RayCount];
            var dirs = new Vector3[RaysScene.RayCount];
            RaysScene.MakeRays(origins, dirs);
            var counter = new ParallelRayCounter(world, origins, dirs, workers);
            return SceneTiming.Measure(Name, world.Bodies.Count, steps, counter.Run, () =>
            {
                counter.Run();
                int parallelHits = counter.Hits;
                if (parallelHits != RaysScene.RayCount)
                    return (false, $"parallel run hit {parallelHits} of {RaysScene.RayCount} rays");
                return (true, $"{parallelHits} rays hit every step through ParallelRanges");
            });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class SphereCastScene
{
    public const string Name = "spherecasts";
    const int CastCount = 1000, SettleSteps = 45;
    static readonly float[] Radii = { 0.2f, 0.25f, 0.3f, 0.35f, 0.4f, 0.5f, 0.6f, 0.7f };

    static int CastAll(PhysicsWorld world, Vector3[] origins, Vector3[] dirs, BodyId floor, out int boxHits)
    {
        QueryFilter filter = QueryFilter.Everything;
        int hits = 0;
        boxHits = 0;
        for (int i = 0; i < origins.Length; i++)
        {
            if (SweepQueries.SphereCast(world.Context, origins[i], Radii[i & 7], dirs[i], 100f, filter, out RayHit hit))
            {
                hits++;
                if (hit.Body != floor) boxHits++;
            }
        }
        return hits;
    }

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            SceneBuild.BuildPile(world, shapes, out BodyId floor);
            SceneBuild.Settle(world, SettleSteps);
            var origins = new Vector3[CastCount];
            var dirs = new Vector3[CastCount];
            var rng = new Random(54321);
            for (int i = 0; i < CastCount; i++)
            {
                float x = (float)(rng.NextDouble() * 24.0 - 12.0);
                float z = (float)(rng.NextDouble() * 24.0 - 12.0);
                float tiltX = (float)(rng.NextDouble() * 0.08 - 0.04);
                float tiltZ = (float)(rng.NextDouble() * 0.08 - 0.04);
                origins[i] = new Vector3(x, 30f, z);
                dirs[i] = Vector3.Normalize(new Vector3(tiltX, -1f, tiltZ));
            }
            return SceneTiming.Measure(Name, world.Bodies.Count, steps,
                () => CastAll(world, origins, dirs, floor, out _), () =>
                {
                    int hits = CastAll(world, origins, dirs, floor, out int boxHits);
                    if (hits != CastCount) return (false, $"{hits} of {CastCount} sphere casts hit");
                    if (boxHits <= 0) return (false, "no sphere cast hit a pile box");
                    return (true, $"{hits} sphere casts hit every step, {boxHits} on pile boxes");
                });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class CreateDestroyScene
{
    public const string Name = "createdestroy";
    const int Batch = 500;

    public static SceneResult Run(int steps, int workers)
    {
        var shapes = new List<IntPtr>();
        PhysicsWorld world = new(new WorldSettings { WorkerThreads = workers });
        try
        {
            IntPtr floorShape = PrimitiveShapes.Box(new Vector3(100f, 1f, 100f));
            shapes.Add(floorShape);
            SceneBuild.Add(world, floorShape, new Vector3(0f, -0.5f, 0f), BodyKind.Static, SceneBuild.NewCollider(world));
            IntPtr boxShape = PrimitiveShapes.Box(Vector3.One);
            shapes.Add(boxShape);
            var batch = new BodyId[Batch];
            var batchColliders = new ColliderId[Batch];
            BodyDesc desc = BodyDesc.Default;
            desc.Shape = boxShape;
            desc.Kind = BodyKind.Dynamic;
            Action step = () =>
            {
                for (int i = 0; i < Batch; i++)
                {
                    float x = -13f + (i % 25) * 1.1f;
                    float z = -10f + (i / 25) * 1.1f;
                    float y = 2f + ((i * 7) % 11) * 0.1f;
                    desc.Pose = new Pose(new Vector3(x, y, z), Quaternion.Identity);
                    ColliderId collider = world.Colliders.Allocate(SurfaceMaterial.Default);
                    batchColliders[i] = collider;
                    batch[i] = world.Bodies.Create(in desc, IntPtr.Zero, new[] { collider });
                }
                for (int i = 0; i < Batch; i++)
                {
                    world.DestroyBody(batch[i]);
                    world.Colliders.Release(batchColliders[i]);
                }
            };
            return SceneTiming.Measure(Name, Batch + 1, steps, step, () =>
            {
                if (world.Bodies.Count != 1) return (false, $"{world.Bodies.Count} bodies remain after the batch");
                if (world.Colliders.Count != 1) return (false, $"{world.Colliders.Count} colliders remain after the batch");
                return (true, $"{Batch} bodies created and destroyed each step; only the floor remains");
            });
        }
        finally
        {
            world.Dispose();
            foreach (IntPtr shape in shapes) ShapeTools.Release(shape);
        }
    }
}

public static class SceneCatalog
{
    public static readonly (string Name, Func<int, int, SceneResult> Run)[] All =
    {
        (PileScene.Name, PileScene.Run),
        ("wall", LargeIslandScenes.Wall),
        ("boxes-10000", LargeIslandScenes.Boxes),
        (SleepersScene.Name, SleepersScene.Run),
        (RagdollScene.Name, RagdollScene.Run),
        (HeightfieldScene.Name, HeightfieldScene.Run),
        (RaysScene.Name, RaysScene.Run),
        (RaysParallelScene.Name, RaysParallelScene.Run),
        (SphereCastScene.Name, SphereCastScene.Run),
        (CreateDestroyScene.Name, CreateDestroyScene.Run),
    };
}
