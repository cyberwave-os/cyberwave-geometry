#include "cyberwave/geometry/quaternion.hpp"

#include "cyberwave/geometry/vector.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

namespace cyberwave
{
namespace geometry
{
namespace quat
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

/// Below this half-angle magnitude a fixed-XYZ decomposition is at gimbal lock.
///
/// The decision is taken on the quantity the split itself divides by -- the
/// length of the quaternion's (w - y, z + x) pair at pitch = +pi/2, of its
/// (w + y, z - x) pair at -pi/2 -- not on sin(pitch), and no longer on the
/// matrix's hypot(R00, R10) either. sin(pitch) cannot tell a steep attitude
/// from a singular one: 1e-7 rad from vertical it is 1 - 5e-15, three ulps from
/// the pole's own value, and testing it discarded a roll the caller still had
/// (CYB-3869). hypot(R00, R10) can tell them apart, but 1 - 2(y^2 + z^2) carries
/// an absolute error of a few 1e-16, so roll and yaw read from the matrix there
/// were each off by ~1e-16 / cos(pitch): 3.5e-4 of rotation at the old 1e-12
/// threshold. The half-angle magnitudes are formed from the quaternion's own
/// components, with no 1 - ... cancellation, so the split is accurate right up
/// to the pole and the threshold only has to clear the rounding noise *at* it:
/// at most 3.2e-16 for from_rpy(r, +/-pi/2, y) over random r and y, so 1e-14
/// keeps a 30x margin. Below it roll is dropped, which costs at most this much
/// rotation; above it the round trip is exact to rounding (~5e-16).
constexpr double kPoleHalfAngleTolerance = 1e-14;

/// Fold an angle from (-2pi, 2pi] into (-pi, pi], the range every branch
/// of the rpy split reports in.
double wrap_to_pi(double angle)
{
    if (angle > kPi)
    {
        return angle - 2.0 * kPi;
    }
    if (angle <= -kPi)
    {
        return angle + 2.0 * kPi;
    }
    return angle;
}

/// Fixed-XYZ roll/pitch/yaw of a *unit* quaternion; shared by to_rpy and to_yaw
/// so the two cannot disagree about where the pole starts.
///
/// Read from the half-angle sum and difference rather than from the rotation
/// matrix (after Bernardes & Viollet, PLOS ONE 17(11), 2022). Expanding
/// q = qz(yaw) * qy(pitch) * qx(roll):
///
///   w - y = A cos((yaw + roll) / 2)    z + x = A sin((yaw + roll) / 2)
///   w + y = B cos((yaw - roll) / 2)    z - x = B sin((yaw - roll) / 2)
///
/// with A = sqrt2 cos(pitch/2 + pi/4) and B = sqrt2 sin(pitch/2 + pi/4), both
/// non-negative for pitch in [-pi/2, pi/2]. So each pair's direction is one
/// half-angle combination, and its length is what goes to zero at one pole.
/// Near a pole the vanishing pair's direction is poorly determined, but that
/// error lands only in the one combination the pair carries (yaw + roll for A,
/// yaw - roll for B), and that combination's weight in the quaternion is the
/// pair's own vanishing length -- so the rebuilt rotation stays exact to
/// rounding. Read from the matrix, roll and yaw each took an independent
/// ~1e-16 / cos(pitch) error, which no combination cancels.
/// The one of q and -q whose first nonzero component, in w, x, y, z order, is
/// positive. Exactly one of the two qualifies (a unit quaternion is never all
/// zeros), and negation is exact, so q and -q map to the same values. Adding
/// +0.0 then turns every -0.0 into +0.0 (and leaves every other value alone),
/// so they map to the same bits too: negation alone would turn the zeros of
/// (1, 0, 0, 0) into -0.0 for (-1, 0, 0, 0), and the angles read from them
/// would carry that sign.
Quaternion canonical_sign(const Quaternion& u)
{
    double lead = u.w;
    if (lead == 0.0)
    {
        lead = u.x;
    }
    if (lead == 0.0)
    {
        lead = u.y;
    }
    if (lead == 0.0)
    {
        lead = u.z;
    }
    const double sign = lead < 0.0 ? -1.0 : 1.0;
    return Quaternion{.x = sign * u.x + 0.0, .y = sign * u.y + 0.0, .z = sign * u.z + 0.0, .w = sign * u.w + 0.0};
}

Rpy split_rpy(const Quaternion& q)
{
    // q and -q are the same rotation. The matrix route was quadratic in q and so
    // blind to the sign; the half-angle pairs below are linear, and negating
    // them moves each atan2 by pi -- exact in theory, not in rounding. Without
    // a fixed representative, q and -q would report rpy a few ulps apart, and a
    // URDF synced from either would churn.
    const Quaternion u = canonical_sign(q);
    const double sum_x = u.z + u.x;
    const double sum_y = u.w - u.y;
    const double diff_x = u.z - u.x;
    const double diff_y = u.w + u.y;
    const double a = std::hypot(sum_y, sum_x);
    const double b = std::hypot(diff_y, diff_x);

    Rpy rpy;
    // Pitch is not where the precision went: read from the matrix it carries an
    // absolute error of ~1e-16 at any attitude, the pole included, so it keeps
    // the formula it always had -- and with it the exact bits a URDF round trip
    // stores. |cos(pitch)| is the length of the matrix's first column.
    // atan2 of the pair, never asin(sin_pitch): asin has infinite slope at 1,
    // so a sin_pitch 2e-16 short of it -- what a double round trip through
    // from_rpy produces -- comes back 2e-8 short of pi/2, and rebuilding from
    // that misses the original quaternion by ~7e-9. atan2 stays well
    // conditioned there, and at the pole itself returns pi/2 to within an ulp,
    // so nothing needs snapping.
    const double r00 = 1.0 - 2.0 * (u.y * u.y + u.z * u.z);
    const double r10 = 2.0 * (u.w * u.z + u.x * u.y);
    // sin(pitch), clamped: rounding can push a legitimately vertical pitch a
    // hair past 1.
    const double sin_pitch = std::clamp(2.0 * (u.w * u.y - u.z * u.x), -1.0, 1.0);
    rpy.pitch = std::atan2(sin_pitch, std::hypot(r00, r10));
    if (a < kPoleHalfAngleTolerance)
    {
        // pitch = +pi/2: only yaw - roll is defined. Attribute it all to yaw,
        // with roll zero, which still rebuilds the rotation through from_rpy.
        rpy.roll = 0.0;
        rpy.yaw = wrap_to_pi(2.0 * std::atan2(diff_x, diff_y));
        return rpy;
    }
    if (b < kPoleHalfAngleTolerance)
    {
        // pitch = -pi/2: only yaw + roll is defined.
        rpy.roll = 0.0;
        rpy.yaw = wrap_to_pi(2.0 * std::atan2(sum_x, sum_y));
        return rpy;
    }
    const double half_sum = std::atan2(sum_x, sum_y);
    const double half_diff = std::atan2(diff_x, diff_y);
    rpy.roll = wrap_to_pi(half_sum - half_diff);
    rpy.yaw = wrap_to_pi(half_sum + half_diff);
    return rpy;
}
} // namespace

Quaternion from_wxyz(double w, double x, double y, double z) { return Quaternion{.x = x, .y = y, .z = z, .w = w}; }

Quaternion from_xyzw(double x, double y, double z, double w) { return Quaternion{.x = x, .y = y, .z = z, .w = w}; }

Quaternion from_wxyz(const std::array<double, 4>& c) { return Quaternion{.x = c[1], .y = c[2], .z = c[3], .w = c[0]}; }

Quaternion from_xyzw(const std::array<double, 4>& c) { return Quaternion{.x = c[0], .y = c[1], .z = c[2], .w = c[3]}; }

std::array<double, 4> to_wxyz(const Quaternion& q) { return {q.w, q.x, q.y, q.z}; }

std::array<double, 4> to_xyzw(const Quaternion& q) { return {q.x, q.y, q.z, q.w}; }

double squared_norm(const Quaternion& q) { return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z; }

double norm(const Quaternion& q) { return std::sqrt(squared_norm(q)); }

bool is_finite(const Quaternion& q)
{
    return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

double dot(const Quaternion& a, const Quaternion& b) { return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z; }

Result<Quaternion> normalize(const Quaternion& q)
{
    if (!is_finite(q))
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidQuaternion, "", "quaternion has a non-finite component");
    }
    const double length = norm(q);
    if (length < kMinQuaternionNorm)
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidQuaternion, "", "quaternion norm is below the minimum");
    }
    return Quaternion{.x = q.x / length, .y = q.y / length, .z = q.z / length, .w = q.w / length};
}

Quaternion multiply(const Quaternion& a, const Quaternion& b)
{
    return Quaternion{
        .x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        .y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        .z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        .w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
    };
}

Quaternion conjugate(const Quaternion& q) { return Quaternion{.x = -q.x, .y = -q.y, .z = -q.z, .w = q.w}; }

Result<Quaternion> inverse(const Quaternion& q)
{
    if (!is_finite(q))
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidQuaternion, "", "quaternion has a non-finite component");
    }
    const double sq = squared_norm(q);
    if (sq < kMinQuaternionNorm * kMinQuaternionNorm)
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidQuaternion, "", "quaternion norm is below the minimum");
    }
    return Quaternion{.x = -q.x / sq, .y = -q.y / sq, .z = -q.z / sq, .w = q.w / sq};
}

Vector3 rotate_unit(const Quaternion& q, const Vector3& v)
{
    // v + 2w(u x v) + 2(u x (u x v)), with u the vector part. Two crosses
    // instead of the q*v*q^-1 sandwich: same result, roughly half the
    // multiplies, and no temporary quaternion.
    const double tx = 2.0 * (q.y * v.z - q.z * v.y);
    const double ty = 2.0 * (q.z * v.x - q.x * v.z);
    const double tz = 2.0 * (q.x * v.y - q.y * v.x);
    return Vector3{
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx),
    };
}

Result<Vector3> rotate(const Quaternion& q, const Vector3& v)
{
    if (!vec::is_finite(v))
    {
        return Result<Vector3>::failure(ErrorCode::kNonFiniteValue, "", "vector has a non-finite component");
    }
    const Result<Quaternion> unit = normalize(q);
    if (!unit)
    {
        return Result<Vector3>(unit.error());
    }
    return rotate_unit(unit.value(), v);
}

namespace
{

/// Normalize both inputs and orient `b` onto the shortest arc from `a`.
struct ShortestArc
{
    Quaternion a;
    Quaternion b;
    double dot = 0.0;
};

Result<ShortestArc> shortest_arc(const Quaternion& a, const Quaternion& b)
{
    const Result<Quaternion> unit_a = normalize(a);
    if (!unit_a)
    {
        return Result<ShortestArc>(unit_a.error());
    }
    const Result<Quaternion> unit_b = normalize(b);
    if (!unit_b)
    {
        return Result<ShortestArc>(unit_b.error());
    }

    ShortestArc arc;
    arc.a = unit_a.value();
    arc.b = unit_b.value();
    arc.dot = dot(arc.a, arc.b);
    if (arc.dot < 0.0)
    {
        arc.b = Quaternion{.x = -arc.b.x, .y = -arc.b.y, .z = -arc.b.z, .w = -arc.b.w};
        arc.dot = -arc.dot;
    }
    // Rounding can push a legitimately identical pair a hair past 1, and acos
    // of that is NaN.
    if (arc.dot > 1.0)
    {
        arc.dot = 1.0;
    }
    return arc;
}

} // namespace

Result<Quaternion> nlerp(const Quaternion& a, const Quaternion& b, double t)
{
    if (!std::isfinite(t))
    {
        return Result<Quaternion>::failure(ErrorCode::kNonFiniteValue, "", "interpolation parameter is not finite");
    }
    const Result<ShortestArc> arc = shortest_arc(a, b);
    if (!arc)
    {
        return Result<Quaternion>(arc.error());
    }
    const Quaternion& left = arc.value().a;
    const Quaternion& right = arc.value().b;
    return normalize(Quaternion{
        .x = left.x + t * (right.x - left.x),
        .y = left.y + t * (right.y - left.y),
        .z = left.z + t * (right.z - left.z),
        .w = left.w + t * (right.w - left.w),
    });
}

Result<Quaternion> slerp(const Quaternion& a, const Quaternion& b, double t)
{
    if (!std::isfinite(t))
    {
        return Result<Quaternion>::failure(ErrorCode::kNonFiniteValue, "", "interpolation parameter is not finite");
    }
    const Result<ShortestArc> arc = shortest_arc(a, b);
    if (!arc)
    {
        return Result<Quaternion>(arc.error());
    }
    if (arc.value().dot > kSlerpLinearThreshold)
    {
        return nlerp(a, b, t);
    }

    const Quaternion& left = arc.value().a;
    const Quaternion& right = arc.value().b;
    const double theta = std::acos(arc.value().dot);
    const double sin_theta = std::sin(theta);
    const double weight_a = std::sin((1.0 - t) * theta) / sin_theta;
    const double weight_b = std::sin(t * theta) / sin_theta;
    return normalize(Quaternion{
        .x = weight_a * left.x + weight_b * right.x,
        .y = weight_a * left.y + weight_b * right.y,
        .z = weight_a * left.z + weight_b * right.z,
        .w = weight_a * left.w + weight_b * right.w,
    });
}

Result<Quaternion> from_axis_angle(const Vector3& axis, double angle)
{
    if (!std::isfinite(angle))
    {
        return Result<Quaternion>::failure(ErrorCode::kNonFiniteValue, "", "angle is not finite");
    }
    const Result<Vector3> unit = vec::normalize_axis(axis);
    if (!unit)
    {
        return Result<Quaternion>(unit.error());
    }
    const double half = angle * 0.5;
    const double sin_half = std::sin(half);
    return Quaternion{
        .x = unit.value().x * sin_half,
        .y = unit.value().y * sin_half,
        .z = unit.value().z * sin_half,
        .w = std::cos(half),
    };
}

Result<AxisAngle> to_axis_angle(const Quaternion& q)
{
    const Result<Quaternion> unit = normalize(q);
    if (!unit)
    {
        return Result<AxisAngle>(unit.error());
    }
    Quaternion u = unit.value();
    // A quaternion and its negation are the same rotation; picking w >= 0 keeps
    // the reported angle in [0, pi] so round-tripping is stable.
    if (u.w < 0.0)
    {
        u = Quaternion{.x = -u.x, .y = -u.y, .z = -u.z, .w = -u.w};
    }
    const double vector_norm = std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
    if (vector_norm < kMinAxisNorm)
    {
        // Identity: the axis is arbitrary. +X with a zero angle round-trips.
        return AxisAngle{Vector3{1.0, 0.0, 0.0}, 0.0};
    }
    const double angle = 2.0 * std::atan2(vector_norm, u.w);
    return AxisAngle{
        Vector3{u.x / vector_norm, u.y / vector_norm, u.z / vector_norm},
        angle,
    };
}

Quaternion from_rpy(double roll, double pitch, double yaw)
{
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    return Quaternion{
        .x = sr * cp * cy - cr * sp * sy,
        .y = cr * sp * cy + sr * cp * sy,
        .z = cr * cp * sy - sr * sp * cy,
        .w = cr * cp * cy + sr * sp * sy,
    };
}

Quaternion from_rpy(const Rpy& rpy) { return from_rpy(rpy.roll, rpy.pitch, rpy.yaw); }

Result<Rpy> to_rpy(const Quaternion& q)
{
    const Result<Quaternion> unit = normalize(q);
    if (!unit)
    {
        return Result<Rpy>(unit.error());
    }
    return split_rpy(unit.value());
}

Quaternion from_yaw(double yaw)
{
    const double half = yaw * 0.5;
    return Quaternion{.x = 0.0, .y = 0.0, .z = std::sin(half), .w = std::cos(half)};
}

Result<double> to_yaw(const Quaternion& q)
{
    const Result<Quaternion> unit = normalize(q);
    if (!unit)
    {
        return Result<double>(unit.error());
    }
    // The yaw of the full split, pole branch included, so to_yaw(q) equals
    // to_rpy(q).yaw everywhere -- including on where the pole starts.
    return split_rpy(unit.value()).yaw;
}

Result<Matrix3> to_matrix(const Quaternion& q)
{
    const Result<Quaternion> unit = normalize(q);
    if (!unit)
    {
        return Result<Matrix3>(unit.error());
    }
    const Quaternion u = unit.value();
    Matrix3 out;
    out.at(0, 0) = 1.0 - 2.0 * (u.y * u.y + u.z * u.z);
    out.at(0, 1) = 2.0 * (u.x * u.y - u.w * u.z);
    out.at(0, 2) = 2.0 * (u.x * u.z + u.w * u.y);
    out.at(1, 0) = 2.0 * (u.x * u.y + u.w * u.z);
    out.at(1, 1) = 1.0 - 2.0 * (u.x * u.x + u.z * u.z);
    out.at(1, 2) = 2.0 * (u.y * u.z - u.w * u.x);
    out.at(2, 0) = 2.0 * (u.x * u.z - u.w * u.y);
    out.at(2, 1) = 2.0 * (u.y * u.z + u.w * u.x);
    out.at(2, 2) = 1.0 - 2.0 * (u.x * u.x + u.y * u.y);
    return out;
}

namespace
{

Vector3 column(const Matrix3& m, int index) { return Vector3{m.at(0, index), m.at(1, index), m.at(2, index)}; }

} // namespace

Result<Quaternion> from_matrix(const Matrix3& m, double tolerance)
{
    for (double component : m.m)
    {
        if (!std::isfinite(component))
        {
            return Result<Quaternion>::failure(ErrorCode::kNonFiniteValue, "", "matrix has a non-finite component");
        }
    }

    const Vector3 c0 = column(m, 0);
    const Vector3 c1 = column(m, 1);
    const Vector3 c2 = column(m, 2);
    const double checks[6] = {
        vec::squared_norm(c0) - 1.0,
        vec::squared_norm(c1) - 1.0,
        vec::squared_norm(c2) - 1.0,
        vec::dot(c0, c1),
        vec::dot(c0, c2),
        vec::dot(c1, c2),
    };
    for (double deviation : checks)
    {
        if (std::abs(deviation) > tolerance)
        {
            return Result<Quaternion>::failure(ErrorCode::kInvalidRotationMatrix, "",
                                               "matrix columns are not orthonormal");
        }
    }
    // Right-handed: a mirrored frame has determinant -1 and no quaternion.
    if (vec::dot(vec::cross(c0, c1), c2) <= 0.0)
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidRotationMatrix, "",
                                           "matrix is left-handed (negative determinant)");
    }

    // Shepperd's method: pick the branch with the largest denominator so the
    // division never amplifies rounding near a 180-degree rotation.
    const double trace = m.at(0, 0) + m.at(1, 1) + m.at(2, 2);
    Quaternion out;
    if (trace > 0.0)
    {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        out.w = 0.25 * s;
        out.x = (m.at(2, 1) - m.at(1, 2)) / s;
        out.y = (m.at(0, 2) - m.at(2, 0)) / s;
        out.z = (m.at(1, 0) - m.at(0, 1)) / s;
    }
    else if (m.at(0, 0) > m.at(1, 1) && m.at(0, 0) > m.at(2, 2))
    {
        const double s = std::sqrt(1.0 + m.at(0, 0) - m.at(1, 1) - m.at(2, 2)) * 2.0;
        out.w = (m.at(2, 1) - m.at(1, 2)) / s;
        out.x = 0.25 * s;
        out.y = (m.at(0, 1) + m.at(1, 0)) / s;
        out.z = (m.at(0, 2) + m.at(2, 0)) / s;
    }
    else if (m.at(1, 1) > m.at(2, 2))
    {
        const double s = std::sqrt(1.0 + m.at(1, 1) - m.at(0, 0) - m.at(2, 2)) * 2.0;
        out.w = (m.at(0, 2) - m.at(2, 0)) / s;
        out.x = (m.at(0, 1) + m.at(1, 0)) / s;
        out.y = 0.25 * s;
        out.z = (m.at(1, 2) + m.at(2, 1)) / s;
    }
    else
    {
        const double s = std::sqrt(1.0 + m.at(2, 2) - m.at(0, 0) - m.at(1, 1)) * 2.0;
        out.w = (m.at(1, 0) - m.at(0, 1)) / s;
        out.x = (m.at(0, 2) + m.at(2, 0)) / s;
        out.y = (m.at(1, 2) + m.at(2, 1)) / s;
        out.z = 0.25 * s;
    }
    return normalize(out);
}

namespace
{

/// Cyclic Jacobi on a 4x4 symmetric matrix. On return `a` is diagonal (its
/// eigenvalues) and the columns of `v` are the matching unit eigenvectors.
void jacobi_eigen4(double (&a)[4][4], double (&v)[4][4])
{
    for (int i = 0; i < 4; ++i)
    {
        for (int j = 0; j < 4; ++j)
        {
            v[i][j] = i == j ? 1.0 : 0.0;
        }
    }
    // Quadratic convergence takes a 4x4 to working precision in a handful of
    // sweeps; the cap only bounds the loop.
    constexpr int kMaxSweeps = 64;
    for (int sweep = 0; sweep < kMaxSweeps; ++sweep)
    {
        bool rotated = false;
        for (int p = 0; p < 3; ++p)
        {
            for (int q = p + 1; q < 4; ++q)
            {
                const double apq = a[p][q];
                // Negligible against both diagonal entries: adding it changes
                // neither in double precision, so zero it instead of rotating.
                const double g = 100.0 * std::abs(apq);
                if (std::abs(a[p][p]) + g == std::abs(a[p][p]) && std::abs(a[q][q]) + g == std::abs(a[q][q]))
                {
                    a[p][q] = 0.0;
                    a[q][p] = 0.0;
                    continue;
                }
                rotated = true;
                const double theta = (a[q][q] - a[p][p]) / (2.0 * apq);
                const double t = (theta >= 0.0 ? 1.0 : -1.0) / (std::abs(theta) + std::sqrt(theta * theta + 1.0));
                const double c = 1.0 / std::sqrt(t * t + 1.0);
                const double s = t * c;
                for (int k = 0; k < 4; ++k)
                {
                    const double akp = a[k][p];
                    const double akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 4; ++k)
                {
                    const double apk = a[p][k];
                    const double aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 4; ++k)
                {
                    const double vkp = v[k][p];
                    const double vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
        if (!rotated)
        {
            return;
        }
    }
}

} // namespace

Result<Quaternion> nearest_from_matrix(const Matrix3& m)
{
    double scale = 0.0;
    for (double component : m.m)
    {
        if (!std::isfinite(component))
        {
            return Result<Quaternion>::failure(ErrorCode::kNonFiniteValue, "", "matrix has a non-finite component");
        }
        scale = std::max(scale, std::abs(component));
    }
    if (scale == 0.0)
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidRotationMatrix, "",
                                           "zero matrix has no nearest rotation");
    }

    // The nearest rotation is invariant under a positive scale; working on
    // entries in [-1, 1] keeps the threshold absolute and rules out overflow.
    Matrix3 n;
    for (int i = 0; i < 9; ++i)
    {
        n.m[static_cast<std::size_t>(i)] = m.m[static_cast<std::size_t>(i)] / scale;
    }

    // Davenport's K for q = (x, y, z, w): q^T K q = trace(R(q)^T n) on unit q,
    // so the eigenvector of the largest eigenvalue is the rotation maximizing
    // trace(R^T n), i.e. minimizing |R - n| in the Frobenius norm.
    const double trace = n.at(0, 0) + n.at(1, 1) + n.at(2, 2);
    const double ax = n.at(2, 1) - n.at(1, 2);
    const double ay = n.at(0, 2) - n.at(2, 0);
    const double az = n.at(1, 0) - n.at(0, 1);
    double k[4][4] = {
        {2.0 * n.at(0, 0) - trace, n.at(0, 1) + n.at(1, 0), n.at(0, 2) + n.at(2, 0), ax},
        {n.at(0, 1) + n.at(1, 0), 2.0 * n.at(1, 1) - trace, n.at(1, 2) + n.at(2, 1), ay},
        {n.at(0, 2) + n.at(2, 0), n.at(1, 2) + n.at(2, 1), 2.0 * n.at(2, 2) - trace, az},
        {ax, ay, az, trace},
    };
    double vectors[4][4];
    jacobi_eigen4(k, vectors);

    int best = 0;
    for (int i = 1; i < 4; ++i)
    {
        if (k[i][i] > k[best][best])
        {
            best = i;
        }
    }
    double runner_up = -std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i)
    {
        if (i != best)
        {
            runner_up = std::max(runner_up, k[i][i]);
        }
    }
    // The gap is twice (s2 + sign(det) * s3) of the singular values, zero
    // exactly when the projection has more than one answer.
    if (k[best][best] - runner_up <= kMinNearestRotationGap)
    {
        return Result<Quaternion>::failure(ErrorCode::kInvalidRotationMatrix, "",
                                           "matrix has no unique nearest rotation");
    }

    Quaternion out{.x = vectors[0][best], .y = vectors[1][best], .z = vectors[2][best], .w = vectors[3][best]};
    // Same sign as from_matrix: Shepperd's pivot is positive. Its branch tests
    // trace > 0, R00 > R11, R00 > R22 and R11 > R22, which on a unit quaternion
    // are 4w^2 > 1, x^2 > y^2, x^2 > z^2 and y^2 > z^2.
    double pivot = 0.0;
    if (4.0 * out.w * out.w > 1.0)
    {
        pivot = out.w;
    }
    else if (out.x * out.x > out.y * out.y && out.x * out.x > out.z * out.z)
    {
        pivot = out.x;
    }
    else if (out.y * out.y > out.z * out.z)
    {
        pivot = out.y;
    }
    else
    {
        pivot = out.z;
    }
    if (pivot < 0.0)
    {
        out = Quaternion{.x = -out.x, .y = -out.y, .z = -out.z, .w = -out.w};
    }
    return normalize(out);
}

} // namespace quat
} // namespace geometry
} // namespace cyberwave
