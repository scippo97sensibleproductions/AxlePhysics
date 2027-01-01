using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>One tyre friction curve: rises to an extremum, then settles to an asymptote.</summary>
[Serializable]
public struct WheelFrictionCurve
{
    [SerializeField] float m_ExtremumSlip, m_ExtremumValue, m_AsymptoteSlip, m_AsymptoteValue, m_Stiffness;

    public float extremumSlip { get => m_ExtremumSlip; set => m_ExtremumSlip = value; }
    public float extremumValue { get => m_ExtremumValue; set => m_ExtremumValue = value; }
    public float asymptoteSlip { get => m_AsymptoteSlip; set => m_AsymptoteSlip = value; }
    public float asymptoteValue { get => m_AsymptoteValue; set => m_AsymptoteValue = value; }
    public float stiffness { get => m_Stiffness; set => m_Stiffness = value; }

    internal FrictionCurve ToCore() => new()
    {
        ExtremumSlip = m_ExtremumSlip,
        ExtremumValue = m_ExtremumValue,
        AsymptoteSlip = m_AsymptoteSlip,
        AsymptoteValue = m_AsymptoteValue,
        Stiffness = m_Stiffness,
    };
}

/// <summary>Where and how a grounded wheel touches the ground.</summary>
public struct WheelHit
{
    Collider m_Collider;
    Vector3 m_Point, m_Normal, m_ForwardDir, m_SidewaysDir;
    float m_Force, m_ForwardSlip, m_SidewaysSlip;

    public Collider collider { get => m_Collider; set => m_Collider = value; }
    public Vector3 point { get => m_Point; set => m_Point = value; }
    public Vector3 normal { get => m_Normal; set => m_Normal = value; }
    public Vector3 forwardDir { get => m_ForwardDir; set => m_ForwardDir = value; }
    public Vector3 sidewaysDir { get => m_SidewaysDir; set => m_SidewaysDir = value; }
    public float force { get => m_Force; set => m_Force = value; }
    public float forwardSlip { get => m_ForwardSlip; set => m_ForwardSlip = value; }
    public float sidewaysSlip { get => m_SidewaysSlip; set => m_SidewaysSlip = value; }
}
