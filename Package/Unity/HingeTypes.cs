using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>A hinge motor. Stored only, except targetVelocity and force which drive the twist axis.</summary>
[Serializable]
public struct JointMotor
{
    [SerializeField] float m_TargetVelocity, m_Force;
    [SerializeField] int m_FreeSpin;

    public float targetVelocity { get => m_TargetVelocity; set => m_TargetVelocity = value; }
    public float force { get => m_Force; set => m_Force = value; }
    public bool freeSpin { get => m_FreeSpin != 0; set => m_FreeSpin = value ? 1 : 0; }
}

/// <summary>Hinge twist limits. Bounciness, bounceMinVelocity and contactDistance are stored only.</summary>
[Serializable]
public struct JointLimits
{
    [SerializeField] float m_Min, m_Max, m_Bounciness, m_BounceMinVelocity, m_ContactDistance;

    public float min { get => m_Min; set => m_Min = value; }
    public float max { get => m_Max; set => m_Max = value; }
    public float bounciness { get => m_Bounciness; set => m_Bounciness = value; }
    public float bounceMinVelocity { get => m_BounceMinVelocity; set => m_BounceMinVelocity = value; }
    public float contactDistance { get => m_ContactDistance; set => m_ContactDistance = value; }
}

/// <summary>Hinge spring towards targetPosition. Public fields, as Unity exposes them.</summary>
[Serializable]
public struct JointSpring
{
    public float spring, damper, targetPosition;
}
