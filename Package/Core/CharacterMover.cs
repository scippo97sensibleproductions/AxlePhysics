using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;

namespace AxlePhysics;

public struct CharacterShape
{
    public float Radius, Height, Skin, StepOffset, SlopeLimitDegrees, MinMoveDistance;
    public bool RecoverOverlap;
}

[Flags]
public enum CharacterSides { None = 0, Sides = 1, Above = 2, Below = 4 }

public struct CharacterHit
{
    public BodyId Body;
    public ColliderId Collider;
    public Vector3 Point, Normal, MoveDirection;
    public float MoveLength;
}

public interface ICharacterFilter
{
    bool Hits(ColliderId other);
}

/// <summary>
/// Moves a capsule through the world: collide, slide, step up and respect slopes, as Unity's CharacterController does. Main thread, between steps.
/// </summary>
public sealed unsafe class CharacterMover : IDisposable
{
    const int MaxSweepHits = 32;
    const int MaxRecordedHits = 32;
    const int MaxSideSlides = 10;
    const int MaxDownSlides = 4;
    const int MaxRecoveryRounds = 4;
    const float Epsilon = 1e-4f;
    const float EdgeProbeInset = 0.01f, EdgeProbeReach = 0.05f;

    readonly WorldContext context;
    // Sensors off, all layers: the caller's filter decides which colliders count.
    static readonly QueryFilter SweepFilter = new() { Layers = 0xFFFFFFFFu, HitSensors = false, HitBackFaces = false };

    readonly RayHit[] sweepBuffer = new RayHit[MaxSweepHits];
    readonly CharacterHit[] hitBuffer = new CharacterHit[MaxRecordedHits];
    readonly ColliderId[] overlapBuffer = new ColliderId[MaxSweepHits];

    IntPtr capsule;
    float capsuleRadius, capsuleHeight;
    bool hasCapsule;
    bool disposed;
    int hitCount;

    public bool Grounded { get; private set; }
    public Vector3 GroundNormal { get; private set; } = Vector3.UnitY;

    public ReadOnlySpan<CharacterHit> Hits => hitBuffer.AsSpan(0, hitCount);

    public CharacterMover(WorldContext context)
    {
        this.context = context ?? throw new ArgumentNullException(nameof(context));
    }

    public CharacterSides Move(ref Vector3 center, Vector3 motion, in CharacterShape shape, ICharacterFilter filter)
    {
        ObjectDisposedException.ThrowIf(disposed, this);
        ArgumentNullException.ThrowIfNull(filter);
        if (!float.IsFinite(motion.X) || !float.IsFinite(motion.Y) || !float.IsFinite(motion.Z)
            || motion.LengthSquared() < shape.MinMoveDistance * shape.MinMoveDistance)
            return CharacterSides.None;

        EnsureCapsule(shape);
        bool wasGrounded = Grounded;
        Vector3 start = center;
        float cosLimit = MathF.Cos(shape.SlopeLimitDegrees * (MathF.PI / 180f));

        if (shape.RecoverOverlap)
            Recover(ref center, filter);

        float highestEdge = start.Y - shape.Height * 0.5f + shape.StepOffset;
        Vector3 recovered = center;
        CharacterSides sides = ApplyMove(ref center, motion, shape, filter, wasGrounded, cosLimit, highestEdge,
            out bool stepUsed, out bool downWalkable, out bool downSteep);
        if (stepUsed && !downWalkable && (downSteep || center.Y > start.Y + shape.StepOffset + 0.01f))
        {
            center = recovered;
            sides = ApplyMove(ref center, motion, shape, filter, wasGrounded: false, cosLimit, highestEdge, out _, out _, out _);
        }
        Grounded = (sides & CharacterSides.Below) != 0;
        return sides;
    }

    void EnsureCapsule(in CharacterShape shape)
    {
        if (hasCapsule && capsuleRadius == shape.Radius && capsuleHeight == shape.Height) return;
        if (capsule != IntPtr.Zero) JoltPhysics.Shape_Release(capsule);
        capsule = PrimitiveShapes.Capsule(shape.Height, shape.Radius, 1);
        capsuleRadius = shape.Radius;
        capsuleHeight = shape.Height;
        hasCapsule = true;
    }

    void Recover(ref Vector3 center, ICharacterFilter filter)
    {
        for (int round = 0; round < MaxRecoveryRounds; round++)
        {
            int count = OverlapQueries.Shape(context, capsule, new Pose(center, Quaternion.Identity), SweepFilter, overlapBuffer);
            if (count == 0) break;
            bool pushed = false;
            for (int i = 0; i < count; i++)
            {
                ColliderId id = overlapBuffer[i];
                if (!filter.Hits(id)) continue;
                BodyId body = context.Colliders.BodyOf(id);
                if (!body.IsValid) continue;
                MotionType motionType = JoltPhysics.BodyInterface_GetMotionType(context.HitBodies, body.Value);
                if (motionType == MotionType.Dynamic) continue;
                RVec3 pos; Quat rot;
                JoltPhysics.BodyInterface_GetPositionAndRotation(context.HitBodies, body.Value, &pos, &rot);
                var bodyPose = new Pose(pos.ToNumerics(), rot.ToNumerics());
                // Only this collider's own shape counts, or a compound would push out of siblings the filter ignores.
                IntPtr otherShape;
                Pose pose;
                if (ShapeTools.TryPart(context, id, body, bodyPose, out IntPtr partShape, out Pose partPose))
                {
                    otherShape = partShape;
                    pose = partPose;
                }
                else
                {
                    otherShape = JoltPhysics.BodyInterface_GetShape(context.HitBodies, body.Value);
                    pose = bodyPose;
                }
                if (otherShape == IntPtr.Zero) continue;
                if (ShapePairs.ComputePenetration(capsule, new Pose(center, Quaternion.Identity), otherShape, pose, out Vector3 dir, out float dist) && dist > 0f)
                {
                    center += dir * dist;
                    pushed = true;
                }
            }
            if (!pushed) break;
        }
    }

    // One decomposition: up, then sideways with slides, then down. The caller redoes it
    // without the step when the step ends steep or high, so this records only its own pass.
    CharacterSides ApplyMove(ref Vector3 center, Vector3 motion, in CharacterShape shape, ICharacterFilter filter,
        bool wasGrounded, float cosLimit, float highestEdge,
        out bool stepUsed, out bool downWalkable, out bool downSteep)
    {
        stepUsed = false; downWalkable = false; downSteep = false;
        hitCount = 0;

        var sides = CharacterSides.None;
        Vector3 horizontal = new(motion.X, 0f, motion.Z);
        bool hasHorizontal = horizontal.LengthSquared() > 0f;

        // Up: the wanted rise, or the height of a step. Meeting a ceiling while stepping is no contact.
        float stepClimbed = 0f;
        if (motion.Y > 0f)
        {
            if (SweepStep(ref center, Vector3.UnitY, motion.Y, shape, filter, recordHits: true, out _, out _)) sides |= CharacterSides.Above;
        }
        else if (wasGrounded && hasHorizontal && shape.StepOffset > 0f)
        {
            SweepStep(ref center, Vector3.UnitY, shape.StepOffset, shape, filter, recordHits: false, out _, out stepClimbed);
            stepUsed = stepClimbed > 0f;
        }

        // Side pass.
        if (hasHorizontal)
            sides |= SidePass(ref center, horizontal, shape, filter, cosLimit, highestEdge);

        // Down pass.
        float downWanted = stepClimbed + MathF.Max(-motion.Y, 0f);
        if (downWanted > 0f)
        {
            sides |= DownPass(ref center, downWanted, shape, filter, cosLimit, highestEdge,
                out downWalkable, out downSteep);
        }
        return sides;
    }

    // Sweeps along direction for wanted metres, leaving the skin gap. On a shortening hit it
    // moves only the travelled part and reports it; otherwise it moves the full wanted length.
    bool SweepStep(ref Vector3 center, Vector3 direction, float wanted, in CharacterShape shape, ICharacterFilter filter,
        bool recordHits, out CharacterHit hit, out float travelled)
    {
        hit = default; travelled = 0f;
        if (wanted <= 0f) return false;
        float len = direction.Length();
        if (len <= Epsilon) return false;
        Vector3 dir = direction / len;

        float skin = MathF.Max(shape.Skin, 0f);
        float sweepDistance = wanted + skin / 0.1f;
        int count = SweepQueries.ShapeCastAll(context, capsule, new Pose(center, Quaternion.Identity), dir, sweepDistance, SweepFilter, sweepBuffer);

        RayHit best = default;
        float bestTravelled = float.PositiveInfinity;
        bool found = false;
        for (int i = 0; i < count; i++)
        {
            RayHit candidate = sweepBuffer[i];
            if (candidate.Collider.Value == 0) continue;
            if (!filter.Hits(candidate.Collider)) continue;
            Vector3 normal = candidate.Normal;
            if (candidate.Distance <= 0f && !StartNormal(center, dir, candidate.Body, candidate.Collider, out normal)) continue;
            float normalLen2 = normal.LengthSquared();
            if (normalLen2 <= 0f || !float.IsFinite(normalLen2)) continue;
            normal /= MathF.Sqrt(normalLen2);
            float dot = Vector3.Dot(dir, normal);
            if (dot >= -Epsilon) continue;
            float denom = MathF.Max(-dot, 0.1f);
            float travel = MathF.Max(0f, candidate.Distance - skin / denom);
            if (travel >= wanted) continue; // did not shorten the wanted length
            if (travel < bestTravelled)
            {
                bestTravelled = travel;
                best = candidate;
                best.Normal = normal;
                found = true;
            }
        }

        if (!found)
        {
            center += dir * wanted;
            travelled = wanted;
            return false;
        }

        travelled = bestTravelled;
        center += dir * travelled;
        hit = new CharacterHit
        {
            Body = best.Body,
            Collider = best.Collider,
            Point = best.Point,
            Normal = best.Normal,
            MoveDirection = dir,
            MoveLength = travelled,
        };
        if (recordHits) RecordHit(hit);
        return true;
    }

    /// <summary>
    /// A sweep that starts in contact gives the opposite of its direction as the normal, so the floor underfoot looks like a wall.
    /// A small step that way shows the real face; false when the step does not press into the body.
    /// </summary>
    bool StartNormal(Vector3 center, Vector3 dir, BodyId body, ColliderId collider, out Vector3 normal)
    {
        normal = default;
        RVec3 position; Quat rotation;
        JoltPhysics.BodyInterface_GetPositionAndRotation(context.HitBodies, body.Value, &position, &rotation);
        var bodyPose = new Pose(position.ToNumerics(), rotation.ToNumerics());
        // Only the hit collider's own shape: the whole compound would answer for siblings too.
        IntPtr other;
        Pose otherPose;
        if (ShapeTools.TryPart(context, collider, body, bodyPose, out IntPtr partShape, out Pose partPose))
        {
            other = partShape;
            otherPose = partPose;
        }
        else
        {
            other = JoltPhysics.BodyInterface_GetShape(context.HitBodies, body.Value);
            otherPose = bodyPose;
        }
        if (other == IntPtr.Zero) return false;
        return ShapePairs.ComputePenetration(capsule, new Pose(center + dir * 0.01f, Quaternion.Identity), other,
            otherPose, out normal, out float depth) && depth > 0f;
    }

    CharacterSides SidePass(ref Vector3 center, Vector3 horizontal, in CharacterShape shape, ICharacterFilter filter,
        float cosLimit, float highestEdge)
    {
        var sides = CharacterSides.None;
        Vector3 original = horizontal;
        Vector3 remaining = horizontal;

        for (int slide = 0; slide < MaxSideSlides; slide++)
        {
            float length = remaining.Length();
            if (length <= Epsilon) break;
            if (!SweepStep(ref center, remaining, length, shape, filter, recordHits: true, out CharacterHit hit, out float travelled)) break;

            Vector3 normal = hit.Normal;
            bool walkable = Walkable(hit, filter, cosLimit, highestEdge, out _);
            bool steep = !walkable && normal.Y > 0f;
            Vector3 slideNormal = steep ? Flatten(normal) : normal;
            if (steep || normal.Y <= 0f) sides |= CharacterSides.Sides;

            Vector3 rest = remaining - hit.MoveDirection * travelled;
            Vector3 slideVec = ProjectOut(rest, slideNormal);
            if (Vector3.Dot(slideVec, original) <= 0f) break;
            remaining = slideVec;
            if (remaining.LengthSquared() <= Epsilon * Epsilon) break;
        }
        return sides;
    }

    CharacterSides DownPass(ref Vector3 center, float wanted, in CharacterShape shape, ICharacterFilter filter,
        float cosLimit, float highestEdge, out bool walkableHit, out bool steepHit)
    {
        walkableHit = false; steepHit = false;
        var sides = CharacterSides.None;
        Vector3 remaining = -Vector3.UnitY * wanted;

        for (int slide = 0; slide <= MaxDownSlides; slide++)
        {
            float length = remaining.Length();
            if (length <= Epsilon) break;
            if (!SweepStep(ref center, remaining, length, shape, filter, recordHits: true, out CharacterHit hit, out float travelled)) break;

            Vector3 normal = hit.Normal;
            if (Walkable(hit, filter, cosLimit, highestEdge, out Vector3 ground))
            {
                GroundNormal = ground;
                walkableHit = true;
                sides |= CharacterSides.Below;
                break;
            }
            if (normal.Y > 0f)
            {
                steepHit = true;
                Vector3 flat = Flatten(normal);
                if (flat.LengthSquared() <= Epsilon * Epsilon) break;
                sides |= CharacterSides.Sides;
                Vector3 rest = remaining - hit.MoveDirection * travelled;
                Vector3 slideVec = ProjectOut(rest, flat);
                if (Vector3.Dot(slideVec, remaining) <= 0f) break;
                remaining = slideVec;
                continue;
            }
            sides |= CharacterSides.Sides;
            Vector3 rest2 = remaining - hit.MoveDirection * travelled;
            Vector3 slide2 = ProjectOut(rest2, normal);
            if (Vector3.Dot(slide2, remaining) <= 0f) break;
            remaining = slide2;
        }
        return sides;
    }

    /// <summary>
    /// Judges the surface, not the contact: a round capsule touches the edge of a flat step at a slant, as if it were a slope.
    /// The surface is found with a short ray just behind the contact. An edge above the step height is a wall, however flat its top.
    /// </summary>
    bool Walkable(in CharacterHit hit, ICharacterFilter filter, float cosLimit, float highestEdge, out Vector3 surface)
    {
        surface = hit.Normal;
        if (hit.Normal.Y <= 0f) return false;
        Vector3 from = hit.Point - Flatten(hit.Normal) * EdgeProbeInset + Vector3.UnitY * EdgeProbeReach;
        int count = RayQueries.RaycastAll(context, from, -Vector3.UnitY, 2f * EdgeProbeReach, SweepFilter, sweepBuffer);
        float nearest = float.PositiveInfinity;
        for (int i = 0; i < count; i++)
        {
            ref RayHit ray = ref sweepBuffer[i];
            if (ray.Distance <= 0f || ray.Distance >= nearest || !filter.Hits(ray.Collider)) continue;
            nearest = ray.Distance;
            surface = ray.Normal;
        }
        if (surface.Y < cosLimit) return false;
        bool edge = Vector3.Dot(surface, hit.Normal) < 0.99f;
        return !edge || hit.Point.Y <= highestEdge + Epsilon;
    }

    static Vector3 Flatten(Vector3 normal)
    {
        var flat = new Vector3(normal.X, 0f, normal.Z);
        float len2 = flat.LengthSquared();
        if (len2 <= Epsilon * Epsilon) return Vector3.Zero;
        return flat / MathF.Sqrt(len2);
    }

    static Vector3 ProjectOut(Vector3 vector, Vector3 unitNormal)
    {
        float into = Vector3.Dot(vector, unitNormal);
        return into < 0f ? vector - unitNormal * into : vector;
    }

    void RecordHit(in CharacterHit hit)
    {
        for (int i = 0; i < hitCount; i++)
            if (hitBuffer[i].Collider.Value == hit.Collider.Value) return;
        if (hitCount < hitBuffer.Length)
            hitBuffer[hitCount++] = hit;
    }

    public void Dispose()
    {
        if (disposed) return;
        disposed = true;
        if (capsule != IntPtr.Zero) { JoltPhysics.Shape_Release(capsule); capsule = IntPtr.Zero; }
        hasCapsule = false;
    }
}
