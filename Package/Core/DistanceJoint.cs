using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;
namespace AxlePhysics;

/// <summary>Native distance-constraint creation. JointStore owns the slots and the world fallback.</summary>
internal static unsafe class DistanceJoint
{
    public static IntPtr Create(IntPtr system, uint body1, uint body2, Vector3 point1, Vector3 point2, DistanceRange range)
    {
        DistanceConstraintSettings s;
        JoltPhysics.DistanceConstraintSettings_Init(&s);
        s.Space = ConstraintSpace.LocalToBodyCom;
        s.Point1 = point1.ToRVec3();
        s.Point2 = point2.ToRVec3();
        float min = MathF.Max(range.Min, 0f);
        float max = MathF.Max(range.Max, min);
        s.MinDistance = min;
        s.MaxDistance = max;
        // Stiffness 0 keeps the initialised hard limit.
        if (range.Spring.Stiffness > 0f)
        {
            s.LimitsSpringSettings = new SpringSettings
            {
                Mode = SpringMode.StiffnessAndDamping,
                FrequencyOrStiffness = range.Spring.Stiffness,
                Damping = range.Spring.Damping,
            };
        }
        return JoltPhysics.DistanceConstraint_Create(system, body1, body2, &s);
    }

    public static float LambdaLength(IntPtr constraint) =>
        JoltPhysics.DistanceConstraint_GetTotalLambdaPosition(constraint).ToNumerics().Length();
}
