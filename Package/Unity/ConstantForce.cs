using System;
using UnityEngine;
namespace AxlePhysics.Unity;

/// <summary>Applies a fixed force and torque to this object's Rigidbody every step.</summary>
[RequireComponent(typeof(Rigidbody))]
public sealed class ConstantForce : MonoBehaviour
{
    [SerializeField] internal Vector3 m_Force, m_RelativeForce, m_Torque, m_RelativeTorque;
    [NonSerialized] Rigidbody _body;

    public Vector3 force { get => m_Force; set => m_Force = value; }
    public Vector3 relativeForce { get => m_RelativeForce; set => m_RelativeForce = value; }
    public Vector3 torque { get => m_Torque; set => m_Torque = value; }
    public Vector3 relativeTorque { get => m_RelativeTorque; set => m_RelativeTorque = value; }

    void FixedUpdate()
    {
        _body ??= GetComponent<Rigidbody>();
        if (_body == null) return;
        if (m_Force != Vector3.zero) _body.AddForce(m_Force, ForceMode.Force);
        if (m_RelativeForce != Vector3.zero) _body.AddRelativeForce(m_RelativeForce, ForceMode.Force);
        if (m_Torque != Vector3.zero) _body.AddTorque(m_Torque, ForceMode.Force);
        if (m_RelativeTorque != Vector3.zero) _body.AddRelativeTorque(m_RelativeTorque, ForceMode.Force);
    }
}
