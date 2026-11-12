// Quaternion algebra, every conversion path, and the degenerate inputs the
// strict core is supposed to reject rather than paper over.
#include "test_support.hpp"

#include <cmath>
#include <vector>

using namespace cyberwave::geometry;

namespace
{

constexpr double kPi = 3.14159265358979323846;

const Quaternion kSample = quat::from_rpy(0.4, -0.5, 0.6);

} // namespace

// --- component order --------------------------------------------------------

TEST(from_xyzw_and_from_wxyz_disagree_on_the_same_numbers)
{
    // The whole reason the named accessors exist: the same four numbers are two
    // different rotations depending on which order you read them in.
    const Quaternion as_wxyz = quat::from_wxyz(0.1, 0.2, 0.3, 0.4);
    const Quaternion as_xyzw = quat::from_xyzw(0.1, 0.2, 0.3, 0.4);
    CHECK(as_wxyz.w == 0.1);
    CHECK(as_xyzw.w == 0.4);
    CHECK(as_wxyz.x == 0.2);
    CHECK(as_xyzw.x == 0.1);
}

TEST(component_order_round_trips)
{
    const auto wxyz = quat::to_wxyz(kSample);
    const auto xyzw = quat::to_xyzw(kSample);
    CHECK_NEAR(quat::from_wxyz(wxyz), kSample, cwtest::kEps);
    CHECK_NEAR(quat::from_xyzw(xyzw), kSample, cwtest::kEps);
    CHECK(wxyz[0] == xyzw[3]);
    CHECK(wxyz[1] == xyzw[0]);
}

// --- algebra ----------------------------------------------------------------

TEST(multiply_is_hamilton_and_not_commutative)
{
    const Quaternion about_x = quat::from_axis_angle(Vector3{1, 0, 0}, kPi / 2).value();
    const Quaternion about_y = quat::from_axis_angle(Vector3{0, 1, 0}, kPi / 2).value();
    const Quaternion xy = quat::multiply(about_x, about_y);
    const Quaternion yx = quat::multiply(about_y, about_x);
    CHECK(!cwtest::same_rotation(xy, yx, 1e-9));

    // multiply(a, b) applies b first: rotating +Z by (x then y) lands on +X
    // going through the y-turn last.
    const Vector3 rotated = quat::rotate_unit(xy, Vector3{0, 0, 1});
    const Vector3 stepwise = quat::rotate_unit(about_x, quat::rotate_unit(about_y, Vector3{0, 0, 1}));
    CHECK_NEAR(rotated, stepwise, 1e-12);
}

TEST(multiply_by_identity_is_a_no_op)
{
    CHECK_NEAR(quat::multiply(kSample, Quaternion::identity()), kSample, cwtest::kEps);
    CHECK_NEAR(quat::multiply(Quaternion::identity(), kSample), kSample, cwtest::kEps);
}

TEST(normalize_scales_to_unit_norm)
{
    const Quaternion scaled{.x = 4.0, .y = 6.0, .z = 8.0, .w = 2.0};
    const auto normalized = quat::normalize(scaled);
    CHECK(normalized.ok());
    CHECK_NEAR(quat::norm(normalized.value()), 1.0, cwtest::kEps);
    // Same direction: the ratio between components is preserved.
    CHECK_NEAR(normalized.value().x / normalized.value().w, 2.0, 1e-12);
}

TEST(normalize_rejects_a_near_zero_quaternion)
{
    const auto result = quat::normalize(Quaternion{.x = 0.0, .y = 0.0, .z = 0.0, .w = 0.0});
    CHECK(!result.ok());
    CHECK(result.error().code == ErrorCode::kInvalidQuaternion);
}

TEST(normalize_rejects_non_finite_components)
{
    const double nan_value = std::nan("");
    CHECK((!quat::normalize(Quaternion{.x = 0, .y = 0, .z = 0, .w = nan_value}).ok()));
    CHECK((!quat::normalize(Quaternion{.x = INFINITY, .y = 0, .z = 0, .w = 1.0}).ok()));
}

TEST(inverse_undoes_a_rotation_even_when_unnormalized)
{
    const Quaternion scaled{.x = 2.0 * kSample.x, .y = 2.0 * kSample.y, .z = 2.0 * kSample.z, .w = 2.0 * kSample.w};
    const auto inverted = quat::inverse(scaled);
    CHECK(inverted.ok());
    const Quaternion product = quat::multiply(scaled, inverted.value());
    CHECK_NEAR(product, Quaternion::identity(), 1e-12);
}

TEST(conjugate_equals_inverse_only_for_unit_input)
{
    const auto inverted = quat::inverse(kSample);
    CHECK(inverted.ok());
    CHECK_NEAR(quat::conjugate(kSample), inverted.value(), 1e-12);

    const Quaternion scaled{.x = 0.0, .y = 0.0, .z = 0.0, .w = 2.0};
    CHECK(!cwtest::near(quat::conjugate(scaled), quat::inverse(scaled).value(), 1e-9));
}

TEST(rotate_matches_the_sandwich_product)
{
    const Vector3 v{1.0, -2.0, 3.5};
    const Quaternion q = kSample;
    // q * (0, v) * q^-1, spelled out, as the reference for the optimized form.
    const Quaternion pure{.x = v.x, .y = v.y, .z = v.z, .w = 0.0};
    const Quaternion sandwiched = quat::multiply(quat::multiply(q, pure), quat::conjugate(q));
    const Vector3 expected{sandwiched.x, sandwiched.y, sandwiched.z};
    CHECK_NEAR(quat::rotate_unit(q, v), expected, 1e-12);
}

TEST(rotate_preserves_length)
{
    const Vector3 v{1.0, -2.0, 3.5};
    const Vector3 rotated = quat::rotate_unit(kSample, v);
    CHECK_NEAR(vec::norm(rotated), vec::norm(v), 1e-12);
}

TEST(rotate_normalizes_its_input_and_rejects_a_degenerate_one)
{
    const Quaternion scaled{.x = 3.0 * kSample.x, .y = 3.0 * kSample.y, .z = 3.0 * kSample.z, .w = 3.0 * kSample.w};
    const Vector3 v{1.0, 0.0, 0.0};
    const auto rotated = quat::rotate(scaled, v);
    CHECK(rotated.ok());
    // Without the normalize, the sandwich would scale the vector by 9.
    CHECK_NEAR(vec::norm(rotated.value()), 1.0, 1e-12);
    CHECK((!quat::rotate(Quaternion{.x = 0, .y = 0, .z = 0, .w = 0}, v).ok()));
}

// --- axis-angle -------------------------------------------------------------

TEST(axis_angle_round_trips)
{
    const Vector3 axis{1.0, 2.0, -2.0}; // deliberately not unit
    const auto q = quat::from_axis_angle(axis, 1.1);
    CHECK(q.ok());
    const auto recovered = quat::to_axis_angle(q.value());
    CHECK(recovered.ok());
    CHECK_NEAR(recovered.value().angle, 1.1, 1e-12);
    CHECK_NEAR(recovered.value().axis, vec::normalize_axis(axis).value(), 1e-12);
}

TEST(from_axis_angle_normalizes_the_axis)
{
    const auto scaled = quat::from_axis_angle(Vector3{0, 0, 5}, 0.7);
    const auto unit = quat::from_axis_angle(Vector3{0, 0, 1}, 0.7);
    CHECK(scaled.ok() && unit.ok());
    CHECK_NEAR(scaled.value(), unit.value(), 1e-15);
}

TEST(from_axis_angle_rejects_a_degenerate_axis)
{
    const auto result = quat::from_axis_angle(Vector3{0, 0, 0}, 1.0);
    CHECK(!result.ok());
    CHECK(result.error().code == ErrorCode::kInvalidAxis);
}

TEST(from_axis_angle_rejects_a_non_finite_angle)
{
    CHECK((!quat::from_axis_angle(Vector3{0, 0, 1}, std::nan("")).ok()));
    CHECK((!quat::from_axis_angle(Vector3{0, 0, 1}, INFINITY).ok()));
}

TEST(to_axis_angle_of_identity_is_a_zero_turn_not_an_error)
{
    const auto result = quat::to_axis_angle(Quaternion::identity());
    CHECK(result.ok());
    CHECK_NEAR(result.value().angle, 0.0, cwtest::kEps);
    // The axis of a null rotation is arbitrary; +X keeps the round trip total.
    CHECK_NEAR(result.value().axis, (Vector3{1, 0, 0}), cwtest::kEps);
}

TEST(to_axis_angle_reports_the_short_way_round)
{
    // A rotation stored with a negative w is the same rotation as its negation;
    // the reported angle should stay within [0, pi] either way.
    const Quaternion q = quat::from_axis_angle(Vector3{0, 0, 1}, 1.5).value();
    const Quaternion negated{.x = -q.x, .y = -q.y, .z = -q.z, .w = -q.w};
    const auto from_negated = quat::to_axis_angle(negated);
    CHECK(from_negated.ok());
    CHECK(from_negated.value().angle >= 0.0 && from_negated.value().angle <= kPi + 1e-12);
    CHECK_NEAR(from_negated.value().angle, 1.5, 1e-12);
}

// --- roll/pitch/yaw ---------------------------------------------------------

TEST(from_rpy_matches_the_fixed_axis_xyz_composition)
{
    const double roll = 0.3;
    const double pitch = -0.4;
    const double yaw = 1.2;
    // Fixed-axis XYZ == intrinsic Z-Y-X == qz * qy * qx.
    const Quaternion composed = quat::multiply(quat::from_axis_angle(Vector3{0, 0, 1}, yaw).value(),
                                               quat::multiply(quat::from_axis_angle(Vector3{0, 1, 0}, pitch).value(),
                                                              quat::from_axis_angle(Vector3{1, 0, 0}, roll).value()));
    CHECK_NEAR(quat::from_rpy(roll, pitch, yaw), composed, 1e-14);
}

TEST(rpy_round_trips_away_from_gimbal_lock)
{
    const Rpy original{0.3, -0.4, 1.2};
    const auto recovered = quat::to_rpy(quat::from_rpy(original));
    CHECK(recovered.ok());
    CHECK_NEAR(recovered.value().roll, original.roll, 1e-12);
    CHECK_NEAR(recovered.value().pitch, original.pitch, 1e-12);
    CHECK_NEAR(recovered.value().yaw, original.yaw, 1e-12);
}

TEST(rpy_reconstructs_the_rotation_at_both_gimbal_lock_poles)
{
    for (double pitch : {kPi / 2, -kPi / 2})
    {
        const Quaternion original = quat::from_rpy(0.3, pitch, 1.2);
        const auto decomposed = quat::to_rpy(original);
        CHECK(decomposed.ok());
        // Roll and yaw are not separable here, so the angles will not match --
        // but they must still rebuild the same rotation.
        CHECK(cwtest::near(decomposed.value().roll, 0.0, 1e-9));
        const Quaternion rebuilt = quat::from_rpy(decomposed.value());
        CHECK_MSG(cwtest::same_rotation(rebuilt, original, 1e-9), "pitch=" + cwtest::to_string(pitch) + " rebuilt " +
                                                                      cwtest::to_string(rebuilt) + " vs " +
                                                                      cwtest::to_string(original));
    }
}

TEST(rpy_keeps_the_roll_of_an_attitude_merely_near_the_pole)
{
    // 1e-7 rad off vertical is not gimbal lock, but sin(pitch) there is
    // 1 - 5e-15 -- within three ulps of the pole's own value. Deciding the
    // singularity on sin threw this roll away and rebuilt a rotation ~1e-7
    // off (CYB-3869).
    for (double pitch : {kPi / 2 - 1e-7, -kPi / 2 + 1e-7})
    {
        const Rpy original{0.7, pitch, -1.2};
        const Quaternion source = quat::from_rpy(original);
        const auto recovered = quat::to_rpy(source);
        CHECK(recovered.ok());
        CHECK_NEAR(recovered.value().roll, original.roll, 1e-8);
        CHECK_NEAR(recovered.value().pitch, original.pitch, 1e-8);
        CHECK_NEAR(recovered.value().yaw, original.yaw, 1e-8);
        CHECK_MSG(cwtest::same_rotation(quat::from_rpy(recovered.value()), source, 1e-9),
                  "pitch=" + cwtest::to_string(pitch));
        // to_yaw has to agree with to_rpy about where the pole starts, or the
        // two disagree by the whole of yaw across this band.
        CHECK_NEAR(quat::to_yaw(source).value(), recovered.value().yaw, 1e-12);
    }
}

TEST(rpy_rebuilds_the_rotation_to_rounding_at_every_distance_from_the_pole)
{
    // Read from the rotation matrix, roll and yaw each took an absolute error
    // of ~1e-16 / cos(pitch) of their own, so just outside the old 1e-12 pole
    // threshold the rebuilt rotation was 3.5e-4 off, and 1e-10 rad from
    // vertical still 3.6e-6 -- where an 11-digit URDF pitch such as
    // 1.57079632679 lands. Read from the half-angle pairs the two errors move
    // together and cancel in the rotation. Below the pole tolerance roll is
    // dropped, which costs at most the distance to the pole itself.
    const Rpy samples[] = {{0.3, 0.0, 1.2}, {-2.9, 0.0, 0.4}, {1.7, 0.0, -3.0}, {0.0, 0.0, 2.2}};
    for (double offset : {0.0, 1e-16, 1e-15, 1e-14, 3e-14, 1e-13, 3e-13, 1e-12, 3e-12, 1e-11, 1e-10, 1e-9, 1e-7})
    {
        for (double pole : {kPi / 2, -kPi / 2})
        {
            for (const Rpy& sample : samples)
            {
                const double pitch = pole > 0 ? pole - offset : pole + offset;
                const Quaternion source = quat::from_rpy(sample.roll, pitch, sample.yaw);
                const auto recovered = quat::to_rpy(source);
                CHECK(recovered.ok());
                const Quaternion rebuilt = quat::from_rpy(recovered.value());
                CHECK_MSG(cwtest::same_rotation(rebuilt, source, 3e-14),
                          "offset=" + cwtest::to_string(offset) + " pitch=" + cwtest::to_string(pitch) + " rebuilt " +
                              cwtest::to_string(rebuilt) + " vs " + cwtest::to_string(source));
                CHECK_NEAR(quat::to_yaw(source).value(), recovered.value().yaw, 0.0);
            }
        }
    }
}

TEST(rpy_reports_every_angle_in_minus_pi_to_pi)
{
    // The pole branch doubles a half angle, which reaches (-2pi, 2pi]; it used
    // to report that unfolded -- 3pi/2 for this quaternion -- while every other
    // attitude came back in (-pi, pi].
    const Quaternion negative_w{.x = 0.5, .y = 0.5, .z = 0.5, .w = -0.5};
    const auto split = quat::to_rpy(negative_w);
    CHECK(split.ok());
    CHECK_NEAR(split.value().pitch, -kPi / 2, 1e-15);
    CHECK_NEAR(split.value().roll, 0.0, 0.0);
    CHECK_NEAR(split.value().yaw, -kPi / 2, 1e-15);
    CHECK(cwtest::same_rotation(quat::from_rpy(split.value()), negative_w, 1e-15));
    for (double sign : {1.0, -1.0})
    {
        for (double pitch : {kPi / 2, 0.4, -kPi / 2})
        {
            for (double yaw : {3.0, -3.0, kPi})
            {
                const Quaternion q = quat::from_rpy(2.9, pitch, yaw);
                const Quaternion flipped{.x = sign * q.x, .y = sign * q.y, .z = sign * q.z, .w = sign * q.w};
                const Rpy out = quat::to_rpy(flipped).value();
                CHECK(out.roll > -kPi && out.roll <= kPi);
                CHECK(out.yaw > -kPi && out.yaw <= kPi);
            }
        }
    }
}

TEST(rpy_of_a_quaternion_and_its_negation_are_bit_identical)
{
    // q and -q are the same rotation, so a URDF synced from either must store
    // the same digits. The matrix route got that for free by being quadratic in
    // q; the half-angle split is linear in q, so it rests on picking one sign.
    const auto same_bits = [](double a, double b) { return a == b && std::signbit(a) == std::signbit(b); };
    std::vector<Quaternion> inputs = {
        // The identity and the half turns, whose zeros negation turns into -0.0.
        Quaternion{.x = 0.0, .y = 0.0, .z = 0.0, .w = 1.0},
        Quaternion{.x = 0.0, .y = 0.0, .z = 0.0, .w = -1.0},
        Quaternion{.x = 0.0, .y = 1.0, .z = 0.0, .w = 0.0},
        Quaternion{.x = 0.0, .y = 0.0, .z = 1.0, .w = 0.0},
        // w == 0, and leading zeros of either sign, where "w >= 0" alone would
        // not pick one of the pair.
        Quaternion{.x = 1.0, .y = 0.0, .z = 0.0, .w = 0.0},
        Quaternion{.x = -0.0, .y = 0.6, .z = -0.8, .w = 0.0},
        Quaternion{.x = 0.0, .y = -0.0, .z = -1.0, .w = -0.0},
        Quaternion{.x = 0.5, .y = 0.5, .z = 0.5, .w = -0.5},
    };
    for (double roll : {0.4, -2.9, 0.0})
    {
        for (double pitch : {-0.5, 1.2, kPi / 2, -kPi / 2, kPi / 2 - 1e-9, -kPi / 2 + 1e-13})
        {
            for (double yaw : {0.6, -3.0, kPi})
            {
                inputs.push_back(quat::from_rpy(roll, pitch, yaw));
            }
        }
    }
    for (const Quaternion& q : inputs)
    {
        const Rpy a = quat::to_rpy(q).value();
        const double yaw = quat::to_yaw(q).value();
        // -q, and every way of signing the zeros of q and -q: +0.0 and -0.0 are
        // one value, so one rotation, and must store the same digits.
        for (double sign : {1.0, -1.0})
        {
            for (int zero_signs = 0; zero_signs < 16; ++zero_signs)
            {
                const auto component = [&](double value, int bit)
                {
                    const double signed_value = sign * value;
                    if (signed_value != 0.0)
                    {
                        return signed_value;
                    }
                    return (zero_signs >> bit & 1) != 0 ? -0.0 : 0.0;
                };
                const Quaternion variant{
                    .x = component(q.x, 0), .y = component(q.y, 1), .z = component(q.z, 2), .w = component(q.w, 3)};
                const Rpy b = quat::to_rpy(variant).value();
                CHECK(same_bits(a.roll, b.roll));
                CHECK(same_bits(a.pitch, b.pitch));
                CHECK(same_bits(a.yaw, b.yaw));
                CHECK(same_bits(yaw, quat::to_yaw(variant).value()));
            }
        }
    }
    // The identity reads as all +0.0, whichever sign it came in.
    const Rpy identity = quat::to_rpy(Quaternion{.x = -0.0, .y = 0.0, .z = -0.0, .w = -1.0}).value();
    CHECK(same_bits(identity.roll, 0.0));
    CHECK(same_bits(identity.pitch, 0.0));
    CHECK(same_bits(identity.yaw, 0.0));
}

TEST(to_rpy_clamps_rather_than_returning_nan_past_the_pole)
{
    // A quaternion whose sin(pitch) rounds a hair above 1 must not become NaN.
    // The clamp predates the move to atan2 and outlives it: atan2 would not
    // produce a NaN here, but it would report a pitch past the pole.
    const Quaternion straight_up = quat::from_rpy(0.0, kPi / 2, 0.0);
    const auto result = quat::to_rpy(straight_up);
    CHECK(result.ok());
    CHECK(!std::isnan(result.value().pitch));
    CHECK_NEAR(result.value().pitch, kPi / 2, 1e-7);
}

TEST(to_rpy_rejects_a_degenerate_quaternion)
{
    CHECK((!quat::to_rpy(Quaternion{.x = 0, .y = 0, .z = 0, .w = 0}).ok()));
}

// --- yaw --------------------------------------------------------------------

TEST(yaw_round_trips_through_from_yaw)
{
    for (double angle : {0.0, 0.75, -2.5, kPi})
    {
        const auto recovered = quat::to_yaw(quat::from_yaw(angle));
        CHECK(recovered.ok());
        CHECK_NEAR(recovered.value(), angle, 1e-12);
    }
}

TEST(from_yaw_agrees_with_from_rpy_and_from_axis_angle)
{
    const double angle = 0.9;
    CHECK_NEAR(quat::from_yaw(angle), quat::from_rpy(0.0, 0.0, angle), 1e-15);
    CHECK_NEAR(quat::from_yaw(angle), (quat::from_axis_angle(Vector3{0, 0, 1}, angle).value()), 1e-15);
}

TEST(yaw_normalizes_first)
{
    const Quaternion scaled{.x = 2.0 * kSample.x, .y = 2.0 * kSample.y, .z = 2.0 * kSample.z, .w = 2.0 * kSample.w};
    const auto from_scaled = quat::to_yaw(scaled);
    const auto from_unit = quat::to_yaw(kSample);
    CHECK(from_scaled.ok() && from_unit.ok());
    CHECK_NEAR(from_scaled.value(), from_unit.value(), 1e-12);
}

TEST(yaw_uses_the_stable_representation_at_gimbal_lock)
{
    const Quaternion up = quat::from_rpy(0.3, kPi / 2.0, 1.2);
    const Quaternion down = quat::from_rpy(0.3, -kPi / 2.0, 1.2);
    const auto up_yaw = quat::to_yaw(up);
    const auto down_yaw = quat::to_yaw(down);
    CHECK(up_yaw.ok() && down_yaw.ok());
    CHECK_NEAR(up_yaw.value(), 0.9, 1e-12);
    CHECK_NEAR(down_yaw.value(), 1.5, 1e-12);
}

// --- rotation matrix --------------------------------------------------------

TEST(matrix_round_trips)
{
    const auto matrix = quat::to_matrix(kSample);
    CHECK(matrix.ok());
    const auto recovered = quat::from_matrix(matrix.value());
    CHECK(recovered.ok());
    CHECK(cwtest::same_rotation(recovered.value(), kSample, 1e-12));
}

TEST(matrix_columns_are_the_rotated_basis_vectors)
{
    const auto matrix = quat::to_matrix(kSample);
    CHECK(matrix.ok());
    const Vector3 x_axis = quat::rotate_unit(kSample, Vector3{1, 0, 0});
    CHECK_NEAR((Vector3({matrix.value().at(0, 0), matrix.value().at(1, 0), matrix.value().at(2, 0)})), x_axis, 1e-12);
}

TEST(from_matrix_covers_every_shepperd_branch)
{
    // One rotation per branch: small angle (trace > 0), then 180 degrees about
    // each axis, where the trace is negative and a different diagonal wins.
    const Quaternion cases[] = {
        quat::from_rpy(0.1, 0.2, 0.3),
        quat::from_axis_angle(Vector3{1, 0, 0}, kPi).value(),
        quat::from_axis_angle(Vector3{0, 1, 0}, kPi).value(),
        quat::from_axis_angle(Vector3{0, 0, 1}, kPi).value(),
    };
    for (const Quaternion& original : cases)
    {
        const auto matrix = quat::to_matrix(original);
        CHECK(matrix.ok());
        const auto recovered = quat::from_matrix(matrix.value());
        CHECK(recovered.ok());
        CHECK_MSG(cwtest::same_rotation(recovered.value(), original, 1e-12),
                  cwtest::to_string(recovered.value()) + " vs " + cwtest::to_string(original));
    }
}

TEST(from_matrix_rejects_a_scaled_matrix)
{
    Matrix3 scaled = quat::to_matrix(kSample).value();
    for (double& component : scaled.m)
    {
        component *= 2.0;
    }
    const auto result = quat::from_matrix(scaled);
    CHECK(!result.ok());
    CHECK(result.error().code == ErrorCode::kInvalidRotationMatrix);
}

TEST(from_matrix_rejects_a_mirrored_matrix)
{
    // Flip one column: still orthonormal, but left-handed, so it is a
    // reflection and no quaternion represents it.
    Matrix3 mirrored = quat::to_matrix(kSample).value();
    mirrored.at(0, 0) = -mirrored.at(0, 0);
    mirrored.at(1, 0) = -mirrored.at(1, 0);
    mirrored.at(2, 0) = -mirrored.at(2, 0);
    const auto result = quat::from_matrix(mirrored);
    CHECK(!result.ok());
    CHECK(result.error().code == ErrorCode::kInvalidRotationMatrix);
}

TEST(from_matrix_rejects_non_finite_input)
{
    Matrix3 broken = Matrix3::identity();
    broken.at(1, 1) = std::nan("");
    const auto result = quat::from_matrix(broken);
    CHECK(!result.ok());
    CHECK(result.error().code == ErrorCode::kNonFiniteValue);
}

TEST(nearest_from_matrix_agrees_with_from_matrix_on_a_rotation)
{
    // Same rotation *and* the same sign, so swapping one call for the other
    // never flips a published quaternion.
    const Quaternion cases[] = {
        kSample,
        quat::from_rpy(0.1, 0.2, 0.3),
        quat::from_rpy(2.9, -1.2, -2.8),
        quat::from_axis_angle(Vector3{1, 0, 0}, kPi).value(),
        quat::from_axis_angle(Vector3{0, 1, 0}, kPi).value(),
        quat::from_axis_angle(Vector3{0, 0, 1}, kPi).value(),
        quat::from_axis_angle(Vector3{1, -2, 0.5}, 2.5).value(),
    };
    for (const Quaternion& original : cases)
    {
        const Matrix3 matrix = quat::to_matrix(original).value();
        const auto strict = quat::from_matrix(matrix);
        const auto nearest = quat::nearest_from_matrix(matrix);
        CHECK(strict.ok());
        CHECK(nearest.ok());
        CHECK_MSG(cwtest::near(nearest.value(), strict.value(), 1e-12),
                  cwtest::to_string(nearest.value()) + " vs " + cwtest::to_string(strict.value()));
    }
}

TEST(nearest_from_matrix_ignores_a_positive_scale)
{
    const Matrix3 rotation = quat::to_matrix(kSample).value();
    for (double factor : {2.0, 1e-200, 1e300})
    {
        Matrix3 scaled = rotation;
        for (double& component : scaled.m)
        {
            component *= factor;
        }
        const auto result = quat::nearest_from_matrix(scaled);
        CHECK(result.ok());
        CHECK(cwtest::same_rotation(result.value(), kSample, 1e-12));
    }
}

TEST(nearest_from_matrix_splits_a_skewed_frame_evenly)
{
    // Unit x and y, and a unit z leaning theta towards x: the nearest rotation
    // turns by theta / 2 about y, halfway between the two candidate frames.
    const double theta = 0.3;
    Matrix3 skewed = Matrix3::identity();
    skewed.at(0, 2) = std::sin(theta);
    skewed.at(2, 2) = std::cos(theta);
    const auto result = quat::nearest_from_matrix(skewed);
    CHECK(result.ok());
    CHECK(cwtest::near(result.value(), quat::from_axis_angle(Vector3{0, 1, 0}, theta / 2).value(), 1e-12));
}

TEST(nearest_from_matrix_is_the_orthogonal_polar_factor)
{
    // For det > 0 the nearest rotation R is the polar factor of M = R P, so
    // R^T M = P must come out symmetric.
    Matrix3 m;
    m.m = {0.93, -0.27, 0.21, 0.31, 0.95, -0.08, -0.18, 0.12, 0.98};
    const auto result = quat::nearest_from_matrix(m);
    CHECK(result.ok());
    const Matrix3 r = quat::to_matrix(result.value()).value();
    double p[3][3] = {};
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            for (int k = 0; k < 3; ++k)
            {
                p[i][j] += r.at(k, i) * m.at(k, j);
            }
        }
    }
    CHECK_NEAR(p[0][1], p[1][0], 1e-14);
    CHECK_NEAR(p[0][2], p[2][0], 1e-14);
    CHECK_NEAR(p[1][2], p[2][1], 1e-14);
}

TEST(nearest_from_matrix_projects_a_reflection_with_a_unique_answer)
{
    // Singular values (3, 2, 1) and det < 0: flipping the smallest is the
    // unique nearest proper rotation, here the identity.
    Matrix3 reflection = Matrix3::identity();
    reflection.at(0, 0) = 3.0;
    reflection.at(1, 1) = 2.0;
    reflection.at(2, 2) = -1.0;
    const auto result = quat::nearest_from_matrix(reflection);
    CHECK(result.ok());
    CHECK(cwtest::near(result.value(), Quaternion::identity(), 1e-12));
}

TEST(nearest_from_matrix_rejects_an_ambiguous_matrix)
{
    Matrix3 mirrored = quat::to_matrix(kSample).value();
    mirrored.at(0, 0) = -mirrored.at(0, 0);
    mirrored.at(1, 0) = -mirrored.at(1, 0);
    mirrored.at(2, 0) = -mirrored.at(2, 0);
    Matrix3 flipped_z = Matrix3::identity();
    flipped_z.at(2, 2) = -1.0;
    Matrix3 rank_one;
    rank_one.m = {1, 0, 0, 0, 0, 0, 0, 0, 0};
    Matrix3 zero;
    zero.m = {};
    for (const Matrix3& matrix : {mirrored, flipped_z, rank_one, zero})
    {
        const auto result = quat::nearest_from_matrix(matrix);
        CHECK(!result.ok());
        CHECK(result.error().code == ErrorCode::kInvalidRotationMatrix);
    }
}

TEST(nearest_from_matrix_rejects_non_finite_input)
{
    for (double bad : {std::nan(""), HUGE_VAL})
    {
        Matrix3 broken = Matrix3::identity();
        broken.at(1, 2) = bad;
        const auto result = quat::nearest_from_matrix(broken);
        CHECK(!result.ok());
        CHECK(result.error().code == ErrorCode::kNonFiniteValue);
    }
}

TEST(to_matrix_rejects_a_degenerate_quaternion)
{
    CHECK((!quat::to_matrix(Quaternion{.x = 0, .y = 0, .z = 0, .w = 0}).ok()));
}

// --- interpolation ----------------------------------------------------------

TEST(slerp_endpoints_are_the_inputs)
{
    const Quaternion a = quat::from_yaw(0.2);
    const Quaternion b = quat::from_yaw(1.4);
    CHECK(cwtest::same_rotation(quat::slerp(a, b, 0.0).value(), a, 1e-12));
    CHECK(cwtest::same_rotation(quat::slerp(a, b, 1.0).value(), b, 1e-12));
}

TEST(slerp_halfway_is_the_half_angle)
{
    const Quaternion a = quat::from_yaw(0.0);
    const Quaternion b = quat::from_yaw(1.0);
    const auto middle = quat::slerp(a, b, 0.5);
    CHECK(middle.ok());
    CHECK_NEAR(quat::to_yaw(middle.value()).value(), 0.5, 1e-12);
}

TEST(slerp_has_constant_angular_velocity)
{
    // The property that distinguishes slerp from nlerp: equal steps in t are
    // equal steps in angle.
    const Quaternion a = quat::from_yaw(0.0);
    const Quaternion b = quat::from_yaw(2.0);
    for (int step = 0; step <= 10; ++step)
    {
        const double t = step / 10.0;
        const auto sample = quat::slerp(a, b, t);
        CHECK(sample.ok());
        CHECK_NEAR(quat::to_yaw(sample.value()).value(), 2.0 * t, 1e-12);
    }
}

TEST(slerp_takes_the_short_way_round)
{
    // b is stored as the antipode of a rotation 0.2 rad away. Without the
    // hemisphere flip this interpolates the long way: a visible 350-degree
    // spin where 10 degrees was meant.
    const Quaternion a = quat::from_yaw(0.0);
    const Quaternion near = quat::from_yaw(0.2);
    const Quaternion antipodal{.x = -near.x, .y = -near.y, .z = -near.z, .w = -near.w};

    const auto middle = quat::slerp(a, antipodal, 0.5);
    CHECK(middle.ok());
    CHECK_NEAR(std::abs(quat::to_yaw(middle.value()).value()), 0.1, 1e-12);
}

TEST(slerp_of_identical_rotations_is_that_rotation)
{
    const Quaternion a = quat::from_rpy(0.3, -0.2, 1.1);
    const auto result = quat::slerp(a, a, 0.37);
    CHECK(result.ok());
    CHECK(cwtest::same_rotation(result.value(), a, 1e-12));
}

TEST(slerp_stays_unit_across_the_arc)
{
    const Quaternion a = quat::from_rpy(0.1, 0.2, 0.3);
    const Quaternion b = quat::from_rpy(-1.2, 0.9, -2.0);
    for (int step = 0; step <= 20; ++step)
    {
        const auto sample = quat::slerp(a, b, step / 20.0);
        CHECK(sample.ok());
        CHECK_NEAR(quat::norm(sample.value()), 1.0, 1e-12);
    }
}

TEST(slerp_falls_back_to_nlerp_when_nearly_parallel)
{
    // Below the threshold the slerp denominator stops being useful; the two
    // must agree closely rather than one of them producing a NaN.
    const Quaternion a = quat::from_yaw(0.0);
    const Quaternion b = quat::from_yaw(1e-4);
    const auto spherical = quat::slerp(a, b, 0.5);
    const auto linear = quat::nlerp(a, b, 0.5);
    CHECK(spherical.ok() && linear.ok());
    CHECK_NEAR(spherical.value(), linear.value(), 1e-15);
}

TEST(nlerp_endpoints_are_the_inputs)
{
    const Quaternion a = quat::from_yaw(0.2);
    const Quaternion b = quat::from_yaw(1.4);
    CHECK(cwtest::same_rotation(quat::nlerp(a, b, 0.0).value(), a, 1e-12));
    CHECK(cwtest::same_rotation(quat::nlerp(a, b, 1.0).value(), b, 1e-12));
}

TEST(nlerp_stays_unit_but_not_constant_speed)
{
    const Quaternion a = quat::from_yaw(0.0);
    const Quaternion b = quat::from_yaw(2.0);
    const auto middle = quat::nlerp(a, b, 0.5);
    CHECK(middle.ok());
    CHECK_NEAR(quat::norm(middle.value()), 1.0, 1e-12);
    // Halfway in t is halfway in angle for nlerp only by symmetry at t=0.5;
    // a quarter of the way is measurably not a quarter of the angle.
    const auto quarter = quat::nlerp(a, b, 0.25);
    CHECK(quarter.ok());
    CHECK(std::abs(quat::to_yaw(quarter.value()).value() - 0.5) > 1e-6);
}

TEST(interpolation_extrapolates_rather_than_clamping)
{
    const Quaternion a = quat::from_yaw(0.0);
    const Quaternion b = quat::from_yaw(0.4);
    const auto ahead = quat::slerp(a, b, 2.0);
    CHECK(ahead.ok());
    CHECK_NEAR(quat::to_yaw(ahead.value()).value(), 0.8, 1e-12);
}

TEST(interpolation_rejects_degenerate_and_non_finite_input)
{
    const Quaternion a = quat::from_yaw(0.3);
    const Quaternion degenerate{.x = 0, .y = 0, .z = 0, .w = 0};
    CHECK(!quat::slerp(a, degenerate, 0.5).ok());
    CHECK(!quat::slerp(degenerate, a, 0.5).ok());
    CHECK(!quat::nlerp(a, degenerate, 0.5).ok());
    CHECK(!quat::slerp(a, a, std::nan("")).ok());
    CHECK(quat::slerp(a, a, std::nan("")).error().code == ErrorCode::kNonFiniteValue);
}

int main() { return cwtest::run_all("quaternion"); }
