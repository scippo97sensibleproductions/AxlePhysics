using System;
using System.Numerics;
using Evergine.Bindings.JoltPhysics;

namespace AxlePhysics;

/// <summary>Centre of mass (body space) and principal inertia around it, in axes turned by Rotation.</summary>
public readonly record struct BodyInertia(Vector3 CenterOfMass, Vector3 Diagonal, Quaternion Rotation)
{
    struct Sym
    {
        public double A00, A01, A02, A11, A12, A22;
        public static Sym Zero => default;
        public static Sym operator +(Sym a, Sym b) => new()
        {
            A00 = a.A00 + b.A00, A01 = a.A01 + b.A01, A02 = a.A02 + b.A02,
            A11 = a.A11 + b.A11, A12 = a.A12 + b.A12, A22 = a.A22 + b.A22
        };
    }

    /// <summary>Mass spread evenly over the parts' volume. With a given centre, the inertia is taken around that point.</summary>
    public static unsafe BodyInertia Compute(ReadOnlySpan<CompoundPart> parts, float mass, Vector3? centerOfMass = null)
    {
        if (parts.Length == 0)
        {
            Vector3 emptyCentre = centerOfMass ?? Vector3.Zero;
            return new BodyInertia(emptyCentre, new Vector3(1f, 1f, 1f), Quaternion.Identity);
        }

        if (mass <= 0f || float.IsNaN(mass) || float.IsInfinity(mass))
            throw new ArgumentOutOfRangeException(nameof(mass), "Mass must be a positive finite number.");

        double totalVolume = 0.0;
        double cx = 0.0, cy = 0.0, cz = 0.0;
        Sym aboutOrigin = Sym.Zero;

        for (int i = 0; i < parts.Length; i++)
        {
            ref readonly CompoundPart part = ref parts[i];
            IntPtr shape = part.Shape;
            Vector3 position = FiniteOrZero(part.Position);
            Quaternion rotation = NormalizedOrIdentity(part.Rotation);

            double volume = 0.0;
            Vector3 partCentre = Vector3.Zero;
            Sym perUnitMass = Sym.Zero;
            bool haveTensor = false;

            double shapeVolume = VolumeOf(shape);
            if (shapeVolume > 0.0)
            {
                Vector3 ownCentre = FiniteOrZero(JoltPhysics.Shape_GetCenterOfMass(shape).ToNumerics());
                float shapeMass;
                Mat44 inertia;
                JoltPhysics.Shape_GetMassProperties(shape, &shapeMass, &inertia);
                if (shapeMass > 0f && float.IsFinite(shapeMass))
                {
                    TensorFromMat44(inertia, 1.0 / shapeMass, out Sym own);
                    perUnitMass = RotateTensor(own, rotation);
                    partCentre = position + Vector3.Transform(ownCentre, rotation);
                    volume = shapeVolume;
                    haveTensor = true;
                }
            }

            // A triangle mesh has no volume or mass (check for zero, NaN, infinity): use its local bounds as a solid box instead.
            if (!haveTensor)
            {
                AABox bounds = JoltPhysics.Shape_GetLocalBounds(shape);
                Vector3 min = bounds.Min.ToNumerics();
                Vector3 max = bounds.Max.ToNumerics();
                if (!IsFinite(min) || !IsFinite(max))
                    continue;

                Vector3 size = max - min;
                double boxVolume = (double)size.X * size.Y * size.Z;
                if (boxVolume <= 0.0 || !double.IsFinite(boxVolume))
                {
                    // A flat mesh (zero thickness on one axis) still has a bounds box; use its
                    // other two axes for the volume share so it contributes inertia.
                    Span<float> dims = [size.X, size.Y, size.Z];
                    int zeros = 0;
                    foreach (float d in dims) if (d <= 0f) zeros++;
                    if (zeros == 1)
                    {
                        boxVolume = 1.0;
                        foreach (float d in dims) if (d > 0f) boxVolume *= d;
                    }
                    else
                        continue;
                }

                Vector3 boxCentre = (min + max) * 0.5f;
                partCentre = position + Vector3.Transform(boxCentre, rotation);
                volume = boxVolume;

                double sx = size.X, sy = size.Y, sz = size.Z;
                Sym boxTensor = new()
                {
                    A00 = (sy * sy + sz * sz) / 12.0,
                    A11 = (sx * sx + sz * sz) / 12.0,
                    A22 = (sx * sx + sy * sy) / 12.0,
                };
                perUnitMass = RotateTensor(boxTensor, rotation);
                haveTensor = true;
            }

            totalVolume += volume;
            cx += volume * partCentre.X;
            cy += volume * partCentre.Y;
            cz += volume * partCentre.Z;

            double partMass = (double)mass * volume;
            Sym partTensor = Scale(perUnitMass, partMass);
            double px = partCentre.X, py = partCentre.Y, pz = partCentre.Z;
            double d2 = px * px + py * py + pz * pz;
            Sym shifted = new()
            {
                A00 = partTensor.A00 + partMass * (d2 - px * px),
                A01 = partTensor.A01 + partMass * (-px * py),
                A02 = partTensor.A02 + partMass * (-px * pz),
                A11 = partTensor.A11 + partMass * (d2 - py * py),
                A12 = partTensor.A12 + partMass * (-py * pz),
                A22 = partTensor.A22 + partMass * (d2 - pz * pz),
            };
            aboutOrigin += shifted;
        }

        if (totalVolume <= 0.0 || !double.IsFinite(totalVolume))
        {
            Vector3 c = centerOfMass ?? Vector3.Zero;
            return new BodyInertia(c, Vector3.One, Quaternion.Identity);
        }

        // partMass used mass*volume, so the total scales with totalVolume; normalise to mass.
        aboutOrigin = Scale(aboutOrigin, 1.0 / totalVolume);

        Vector3 naturalCentre = new(
            (float)(cx / totalVolume), (float)(cy / totalVolume), (float)(cz / totalVolume));
        Vector3 returnedCentre = centerOfMass ?? naturalCentre;

        // aboutOrigin is the tensor about the body origin; shift it to the natural centre first.
        Sym aboutNatural = ParallelAxis(aboutOrigin, (double)mass, naturalCentre, add: false);
        // Then shift from the natural centre to the returned centre (a no-op when they coincide).
        Sym aboutReturned = ParallelAxis(aboutNatural, (double)mass, returnedCentre - naturalCentre, add: true);
        return Diagonalise(returnedCentre, aboutReturned);
    }

    static Sym Scale(Sym s, double f) => new()
    {
        A00 = s.A00 * f, A01 = s.A01 * f, A02 = s.A02 * f,
        A11 = s.A11 * f, A12 = s.A12 * f, A22 = s.A22 * f
    };

    // Parallel axis: I about a point at offset d from the centre is I_centre + m*(|d|^2 E - d d^T).
    // add=true moves centre -> point, add=false moves point -> centre.
    static Sym ParallelAxis(Sym tensor, double mass, Vector3 d, bool add)
    {
        double sign = add ? 1.0 : -1.0;
        double x = d.X, y = d.Y, z = d.Z;
        double d2 = x * x + y * y + z * z;
        return new Sym
        {
            A00 = tensor.A00 + sign * mass * (d2 - x * x),
            A01 = tensor.A01 + sign * mass * (-x * y),
            A02 = tensor.A02 + sign * mass * (-x * z),
            A11 = tensor.A11 + sign * mass * (d2 - y * y),
            A12 = tensor.A12 + sign * mass * (-y * z),
            A22 = tensor.A22 + sign * mass * (d2 - z * z),
        };
    }

    static void TensorFromMat44(Mat44 m, double factor, out Sym s)
    {
        // Jolt Mat44 is column-major: row i, column j is M_(4*j + i). For a symmetric tensor
        // the (0,1), (0,2) and (1,2) entries are M_4, M_8 and M_9.
        s = new Sym
        {
            A00 = Safe(m.M_0) * factor,
            A01 = Safe(m.M_4) * factor,
            A02 = Safe(m.M_8) * factor,
            A11 = Safe(m.M_5) * factor,
            A12 = Safe(m.M_9) * factor,
            A22 = Safe(m.M_10) * factor,
        };
    }

    static Sym RotateTensor(Sym s, Quaternion q)
    {
        double x = q.X, y = q.Y, z = q.Z, w = q.W;
        double r00 = 1.0 - 2.0 * (y * y + z * z);
        double r01 = 2.0 * (x * y - z * w);
        double r02 = 2.0 * (x * z + y * w);
        double r10 = 2.0 * (x * y + z * w);
        double r11 = 1.0 - 2.0 * (x * x + z * z);
        double r12 = 2.0 * (y * z - x * w);
        double r20 = 2.0 * (x * z - y * w);
        double r21 = 2.0 * (y * z + x * w);
        double r22 = 1.0 - 2.0 * (x * x + y * y);

        double t00 = r00 * s.A00 + r01 * s.A01 + r02 * s.A02;
        double t01 = r00 * s.A01 + r01 * s.A11 + r02 * s.A12;
        double t02 = r00 * s.A02 + r01 * s.A12 + r02 * s.A22;
        double t10 = r10 * s.A00 + r11 * s.A01 + r12 * s.A02;
        double t11 = r10 * s.A01 + r11 * s.A11 + r12 * s.A12;
        double t12 = r10 * s.A02 + r11 * s.A12 + r12 * s.A22;
        double t20 = r20 * s.A00 + r21 * s.A01 + r22 * s.A02;
        double t21 = r20 * s.A01 + r21 * s.A11 + r22 * s.A12;
        double t22 = r20 * s.A02 + r21 * s.A12 + r22 * s.A22;

        return new Sym
        {
            A00 = t00 * r00 + t01 * r01 + t02 * r02,
            A01 = 0.5 * ((t00 * r10 + t01 * r11 + t02 * r12) + (t10 * r00 + t11 * r01 + t12 * r02)),
            A02 = 0.5 * ((t00 * r20 + t01 * r21 + t02 * r22) + (t20 * r00 + t21 * r01 + t22 * r02)),
            A11 = t10 * r10 + t11 * r11 + t12 * r12,
            A12 = 0.5 * ((t10 * r20 + t11 * r21 + t12 * r22) + (t20 * r10 + t21 * r11 + t22 * r12)),
            A22 = t20 * r20 + t21 * r21 + t22 * r22,
        };
    }

    static BodyInertia Diagonalise(Vector3 centre, Sym s)
    {
        double scale = Math.Max(Math.Abs(s.A00), Math.Max(Math.Abs(s.A11), Math.Abs(s.A22)));
        if (scale == 0.0 || !double.IsFinite(scale))
            return new BodyInertia(centre, new Vector3(1e-7f, 1e-7f, 1e-7f), Quaternion.Identity);

        double off = Math.Max(Math.Abs(s.A01), Math.Max(Math.Abs(s.A02), Math.Abs(s.A12)));
        if (off <= 1e-6 * scale)
        {
            Vector3 diag = new((float)ClampMin(s.A00), (float)ClampMin(s.A11), (float)ClampMin(s.A22));
            return new BodyInertia(centre, diag, Quaternion.Identity);
        }

        // Jacobi: turn away the largest off-diagonal pairs until none is left. The columns of v become the principal axes.
        Span<double> a = [s.A00, s.A01, s.A02, s.A01, s.A11, s.A12, s.A02, s.A12, s.A22];
        Span<double> v = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        for (int sweep = 0; sweep < 50; sweep++)
        {
            if (Math.Max(Math.Abs(a[1]), Math.Max(Math.Abs(a[2]), Math.Abs(a[5]))) <= 1e-12 * scale) break;
            JacobiTurn(a, v, 0, 1);
            JacobiTurn(a, v, 0, 2);
            JacobiTurn(a, v, 1, 2);
        }
        if (v[0] * (v[4] * v[8] - v[5] * v[7]) - v[1] * (v[3] * v[8] - v[5] * v[6]) + v[2] * (v[3] * v[7] - v[4] * v[6]) < 0.0)
            for (int row = 0; row < 3; row++) v[row * 3] = -v[row * 3];
        return new BodyInertia(centre, new Vector3((float)ClampMin(a[0]), (float)ClampMin(a[4]), (float)ClampMin(a[8])),
            MatrixToQuaternion(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]));
    }

    // One rotation in the plane of axes p and q that makes a[p,q] zero: a = J^T a J, v = v J. Both are row-major.
    static void JacobiTurn(Span<double> a, Span<double> v, int p, int q)
    {
        double apq = a[p * 3 + q];
        if (apq == 0.0) return;
        double tau = (a[q * 3 + q] - a[p * 3 + p]) / (2.0 * apq);
        double t = (tau >= 0.0 ? 1.0 : -1.0) / (Math.Abs(tau) + Math.Sqrt(1.0 + tau * tau));
        double c = 1.0 / Math.Sqrt(1.0 + t * t), s = t * c;
        for (int k = 0; k < 3; k++)
        {
            double kp = a[k * 3 + p], kq = a[k * 3 + q];
            a[k * 3 + p] = c * kp - s * kq; a[k * 3 + q] = s * kp + c * kq;
        }
        for (int k = 0; k < 3; k++)
        {
            double pk = a[p * 3 + k], qk = a[q * 3 + k];
            a[p * 3 + k] = c * pk - s * qk; a[q * 3 + k] = s * pk + c * qk;
            double vp = v[k * 3 + p], vq = v[k * 3 + q];
            v[k * 3 + p] = c * vp - s * vq; v[k * 3 + q] = s * vp + c * vq;
        }
    }

    static double ClampMin(double v) => v < 1e-7 ? 1e-7 : v;

    static double VolumeOf(IntPtr shape)
    {
        if (shape == IntPtr.Zero) return 0.0;
        float v = JoltPhysics.Shape_GetVolume(shape);
        return float.IsNaN(v) || float.IsInfinity(v) ? 0.0 : (double)v;
    }

    static double Safe(float v) => float.IsNaN(v) || float.IsInfinity(v) ? 0.0 : (double)v;

    static bool IsFinite(Vector3 v) => float.IsFinite(v.X) && float.IsFinite(v.Y) && float.IsFinite(v.Z);

    static Vector3 FiniteOrZero(Vector3 v) => IsFinite(v) ? v : Vector3.Zero;

    static Quaternion NormalizedOrIdentity(Quaternion q)
    {
        if (!float.IsFinite(q.X) || !float.IsFinite(q.Y) || !float.IsFinite(q.Z) || !float.IsFinite(q.W))
            return Quaternion.Identity;
        float len2 = q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W;
        if (len2 <= 0f || float.IsNaN(len2) || float.IsInfinity(len2))
            return Quaternion.Identity;
        float inv = 1f / MathF.Sqrt(len2);
        return new Quaternion(q.X * inv, q.Y * inv, q.Z * inv, q.W * inv);
    }

    static Quaternion MatrixToQuaternion(double m00, double m01, double m02, double m10, double m11, double m12, double m20, double m21, double m22)
    {
        double trace = m00 + m11 + m22;
        double x, y, z, w;
        if (trace > 0.0)
        {
            double s = Math.Sqrt(trace + 1.0) * 2.0;
            w = 0.25 * s;
            x = (m21 - m12) / s;
            y = (m02 - m20) / s;
            z = (m10 - m01) / s;
        }
        else if (m00 > m11 && m00 > m22)
        {
            double s = Math.Sqrt(1.0 + m00 - m11 - m22) * 2.0;
            w = (m21 - m12) / s;
            x = 0.25 * s;
            y = (m01 + m10) / s;
            z = (m02 + m20) / s;
        }
        else if (m11 > m22)
        {
            double s = Math.Sqrt(1.0 + m11 - m00 - m22) * 2.0;
            w = (m02 - m20) / s;
            x = (m01 + m10) / s;
            y = 0.25 * s;
            z = (m12 + m21) / s;
        }
        else
        {
            double s = Math.Sqrt(1.0 + m22 - m00 - m11) * 2.0;
            w = (m10 - m01) / s;
            x = (m02 + m20) / s;
            y = (m12 + m21) / s;
            z = 0.25 * s;
        }
        double len = Math.Sqrt(x * x + y * y + z * z + w * w);
        if (len <= 0.0 || !double.IsFinite(len))
            return Quaternion.Identity;
        return new Quaternion((float)(x / len), (float)(y / len), (float)(z / len), (float)(w / len));
    }
}
