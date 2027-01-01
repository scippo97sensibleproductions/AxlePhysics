using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>
/// Unity's spring joint: a distance constraint between the anchors, springy between
/// minDistance and maxDistance beyond the distance the anchors were apart when the
/// frames were computed. <see cref="tolerance"/> is stored only, Jolt solves every step.
/// </summary>
[ExecuteAlways]
public sealed class SpringJoint : Joint
{
    [SerializeField] internal float m_Spring = 10f;
    [SerializeField] internal float m_Damper = 0.2f;
    [SerializeField] internal float m_MinDistance;
    [SerializeField] internal float m_MaxDistance;
    [SerializeField] internal float m_Tolerance = 0.025f;

    [NonSerialized] float m_RestOffset;
    [NonSerialized] Pose m_RestFrameA, m_RestFrameB;
    [NonSerialized] bool m_RestReady;

    public float spring
    {
        get => m_Spring;
        set { if (m_Spring == value) return; m_Spring = value; Touch(OtherChanged); }
    }

    public float damper
    {
        get => m_Damper;
        set { if (m_Damper == value) return; m_Damper = value; Touch(OtherChanged); }
    }

    public float minDistance
    {
        get => m_MinDistance;
        set { if (m_MinDistance == value) return; m_MinDistance = value; Touch(OtherChanged); }
    }

    public float maxDistance
    {
        get => m_MaxDistance;
        set { if (m_MaxDistance == value) return; m_MaxDistance = value; Touch(OtherChanged); }
    }

    public float tolerance
    {
        get => m_Tolerance;
        set { if (m_Tolerance == value) return; m_Tolerance = value; Touch(OtherChanged); }
    }

    internal override JointDesc BuildDesc(BodyId bodyA, BodyId bodyB)
    {
        if (!m_RestReady || FrameA != m_RestFrameA || FrameB != m_RestFrameB)
        {
            m_RestOffset = RestDistance(bodyA, bodyB);
            m_RestFrameA = FrameA;
            m_RestFrameB = FrameB;
            m_RestReady = true;
        }
        DistanceRange range = m_Spring > 0f
            ? new DistanceRange(m_RestOffset + m_MinDistance, m_RestOffset + m_MaxDistance, new AxlePhysics.JointSpring(m_Spring, m_Damper))
            : new DistanceRange(m_RestOffset + m_MinDistance, float.MaxValue / 4f, default);
        return new JointDesc
        {
            BodyA = bodyA,
            BodyB = bodyB,
            FrameA = FrameA,
            FrameB = FrameB,
            BodiesCollide = m_EnableCollision,
            Distance = range,
        };
    }

    internal override (System.Numerics.Vector3 Position, System.Numerics.Quaternion Rotation, System.Numerics.Vector3 Velocity, System.Numerics.Vector3 Angular) DriveTarget()
        => (System.Numerics.Vector3.Zero, System.Numerics.Quaternion.Identity, System.Numerics.Vector3.Zero, System.Numerics.Vector3.Zero);

    float RestDistance(BodyId bodyA, BodyId bodyB)
    {
        if (!PhysicsRuntime.Exists) return 0f;
        var bodies = PhysicsRuntime.World.Bodies;
        System.Numerics.Vector3 worldA = bodyA.IsValid
            ? bodies.GetPose(bodyA).Position + System.Numerics.Vector3.Transform(FrameA.Position, bodies.GetPose(bodyA).Rotation)
            : FrameA.Position;
        System.Numerics.Vector3 worldB = bodyB.IsValid
            ? bodies.GetPose(bodyB).Position + System.Numerics.Vector3.Transform(FrameB.Position, bodies.GetPose(bodyB).Rotation)
            : FrameB.Position;
        return (worldB - worldA).Length();
    }
}
