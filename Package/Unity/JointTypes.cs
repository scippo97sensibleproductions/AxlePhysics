using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>How an axis moves.</summary>
public enum ConfigurableJointMotion { Locked = 0, Limited = 1, Free = 2 }
/// <summary>Which drives control rotation.</summary>
public enum RotationDriveMode { XYAndZ = 0, Slerp = 1 }
/// <summary>Projection applied when the joint is stretched; stored only here.</summary>
public enum JointProjectionMode { None = 0, PositionAndRotation = 1 }

/// <summary>A position or velocity motor.</summary>
[Serializable]
public struct JointDrive
{
    [SerializeField] float m_PositionSpring, m_PositionDamper, m_MaximumForce;
    [SerializeField] bool m_UseAcceleration;

    public float positionSpring { get => m_PositionSpring; set => m_PositionSpring = value; }
    public float positionDamper { get => m_PositionDamper; set => m_PositionDamper = value; }
    public float maximumForce { get => m_MaximumForce; set => m_MaximumForce = value; }
    public bool useAcceleration { get => m_UseAcceleration; set => m_UseAcceleration = value; }
}

/// <summary>A soft limit on one axis.</summary>
[Serializable]
public struct SoftJointLimit
{
    [SerializeField] float m_Limit, m_Bounciness, m_ContactDistance;

    public float limit { get => m_Limit; set => m_Limit = value; }
    public float bounciness { get => m_Bounciness; set => m_Bounciness = value; }
    public float contactDistance { get => m_ContactDistance; set => m_ContactDistance = value; }
}

/// <summary>Spring of a soft limit.</summary>
[Serializable]
public struct SoftJointLimitSpring
{
    [SerializeField] float m_Spring, m_Damper;

    public float spring { get => m_Spring; set => m_Spring = value; }
    public float damper { get => m_Damper; set => m_Damper = value; }
}
