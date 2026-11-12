"""Behaviour of the Python binding itself, as opposed to numeric conformance.

The golden suite proves the arithmetic matches C++. This file covers what only
exists on the Python side: handle lifetimes, the strict/lenient split, and the
named-component discipline the whole library exists to enforce.
"""

from __future__ import annotations

import gc
import math

import pytest

from cyberwave_geometry import (
    ErrorCode,
    GeometryError,
    JointType,
    Quaternion,
    Transform,
    Vector3,
    compat,
    core_version,
)
from cyberwave_geometry import quaternion as quat
from cyberwave_geometry import transform as tf
from cyberwave_geometry.fk import (
    JointDescription,
    MimicSpec,
    RobotDescription,
    RobotTree,
    SensorDescription,
    joint_type_from_string,
)


def two_link_arm() -> RobotDescription:
    return RobotDescription(
        links=["base_link", "upper_arm", "forearm"],
        joints=[
            JointDescription(
                name="shoulder",
                parent_link="base_link",
                child_link="upper_arm",
                type=JointType.REVOLUTE,
                origin=Transform(Vector3(0, 0, 1), Quaternion.identity()),
                axis=Vector3(0, 0, 1),
            ),
            JointDescription(
                name="elbow",
                parent_link="upper_arm",
                child_link="forearm",
                type=JointType.REVOLUTE,
                origin=Transform(Vector3(1, 0, 0), Quaternion.identity()),
                axis=Vector3(0, 1, 0),
            ),
        ],
        sensors=[
            SensorDescription(
                name="wrist_camera",
                parent_link="forearm",
                extrinsic=Transform(Vector3(0.1, 0, 0), Quaternion.identity()),
            )
        ],
    )


# --- component order --------------------------------------------------------


def test_xyzw_and_wxyz_are_different_readings_of_the_same_numbers():
    numbers = [0.1, 0.2, 0.3, 0.4]
    assert Quaternion.from_wxyz(numbers).w == 0.1
    assert Quaternion.from_xyzw(numbers).w == 0.4


def test_component_order_round_trips():
    original = quat.from_rpy(0.4, -0.5, 0.6)
    assert Quaternion.from_wxyz(original.to_wxyz()) == original
    assert Quaternion.from_xyzw(original.to_xyzw()) == original


def test_dict_round_trip_keeps_named_components():
    original = quat.from_rpy(0.1, 0.2, 0.3)
    assert Quaternion.from_dict(original.to_dict()) == original
    assert set(original.to_dict()) == {"w", "x", "y", "z"}


# --- strictness -------------------------------------------------------------


@pytest.mark.parametrize(
    ("call", "code"),
    [
        (
            lambda: quat.normalize(Quaternion(x=0, y=0, z=0, w=0)),
            ErrorCode.INVALID_QUATERNION,
        ),
        (
            lambda: quat.inverse(Quaternion(x=0, y=0, z=0, w=0)),
            ErrorCode.INVALID_QUATERNION,
        ),
        (
            lambda: quat.to_rpy(Quaternion(x=0, y=0, z=0, w=0)),
            ErrorCode.INVALID_QUATERNION,
        ),
        (
            lambda: quat.to_yaw(Quaternion(x=0, y=0, z=0, w=0)),
            ErrorCode.INVALID_QUATERNION,
        ),
        (
            lambda: quat.to_matrix(Quaternion(x=0, y=0, z=0, w=0)),
            ErrorCode.INVALID_QUATERNION,
        ),
        (lambda: quat.from_axis_angle(Vector3(0, 0, 0), 1.0), ErrorCode.INVALID_AXIS),
        (
            lambda: quat.rotate(Quaternion(x=0, y=0, z=0, w=0), Vector3(1, 0, 0)),
            ErrorCode.INVALID_QUATERNION,
        ),
        (
            lambda: tf.normalize(
                Transform(Vector3(1, 2, 3), Quaternion(x=0, y=0, z=0, w=0))
            ),
            ErrorCode.INVALID_QUATERNION,
        ),
    ],
)
def test_degenerate_input_raises_rather_than_defaulting(call, code):
    with pytest.raises(GeometryError) as caught:
        call()
    assert caught.value.code is code


def test_a_non_finite_quaternion_is_rejected():
    with pytest.raises(GeometryError):
        quat.normalize(Quaternion(x=0, y=0, z=0, w=float("nan")))
    with pytest.raises(GeometryError):
        quat.normalize(Quaternion(x=float("inf"), y=0, z=0, w=1.0))


def test_from_matrix_rejects_a_wrong_length_sequence():
    with pytest.raises(ValueError, match="9 matrix components"):
        quat.from_matrix([1, 0, 0, 0, 1, 0])


def test_from_matrix_rejects_a_scaled_matrix():
    scaled = [
        component * 2.0 for component in quat.to_matrix(quat.from_rpy(0.1, 0.2, 0.3))
    ]
    with pytest.raises(GeometryError) as caught:
        quat.from_matrix(scaled)
    assert caught.value.code is ErrorCode.INVALID_ROTATION_MATRIX


def test_nearest_from_matrix_projects_what_from_matrix_rejects():
    original = quat.from_rpy(0.1, 0.2, 0.3)
    scaled = [component * 2.0 for component in quat.to_matrix(original)]
    projected = quat.nearest_from_matrix(scaled)
    assert projected.to_xyzw() == pytest.approx(original.to_xyzw(), abs=1e-12)


def test_nearest_from_matrix_refuses_an_ambiguous_matrix():
    with pytest.raises(ValueError, match="9 matrix components"):
        quat.nearest_from_matrix([1, 0, 0, 0, 1, 0])
    with pytest.raises(GeometryError) as caught:
        quat.nearest_from_matrix([1, 0, 0, 0, 1, 0, 0, 0, -1])
    assert caught.value.code is ErrorCode.INVALID_ROTATION_MATRIX


# --- lenient adapters -------------------------------------------------------


def test_compat_falls_back_to_identity_where_the_core_raises():
    assert compat.normalize_quaternion_or_identity(
        {"w": 0, "x": 0, "y": 0, "z": 0}
    ) == (Quaternion.identity())
    assert compat.normalize_quaternion_or_identity(None) == Quaternion.identity()
    assert compat.normalize_quaternion_or_identity("nonsense") == Quaternion.identity()


def test_compat_normalizes_euler_shaped_garbage_rather_than_scaling_by_it():
    # The historical failure: Euler angles stored under x/y/z read as a
    # quaternion, whose non-unit norm silently scales every rotated vector.
    stored = {"w": 1.0, "x": 0.0, "y": 0.0, "z": 1.57}
    normalized = compat.normalize_quaternion_or_identity(stored)
    assert math.isclose(normalized.norm, 1.0, abs_tol=1e-12)


def test_compat_reads_a_four_element_list_as_wxyz():
    assert compat.coerce_quaternion([1.0, 0.0, 0.0, 0.0]) == Quaternion.identity()
    assert compat.coerce_quaternion([0.0, 1.0, 0.0, 0.0]) == Quaternion(
        x=1.0, y=0.0, z=0.0, w=0.0
    )


def test_compat_wire_order_must_be_named():
    numbers = [0.1, 0.2, 0.3, 0.4]
    assert compat.quaternion_from_wire(numbers, order="wxyz").w == 0.1
    assert compat.quaternion_from_wire(numbers, order="xyzw").w == 0.4
    with pytest.raises(ValueError, match="wxyz"):
        compat.quaternion_from_wire(numbers, order="whatever")


def test_compat_wire_reads_any_four_long_sequence():
    """A numpy array is the shape MuJoCo actually hands you.

    Narrowing this to list/tuple made ``data.xquat[i]`` read as the identity
    with no error at all, which is precisely the silent-wrong-answer this
    helper exists to prevent.
    """
    numpy = pytest.importorskip("numpy")

    array = numpy.array([0.1, 0.2, 0.3, 0.4])
    assert compat.quaternion_from_wire(array, order="wxyz").w == pytest.approx(0.1)
    assert compat.quaternion_from_wire(array, order="xyzw").w == pytest.approx(0.4)

    # A sequence of the wrong length, and a string, still fall back rather than
    # producing a half-read quaternion.
    assert compat.quaternion_from_wire(numpy.array([1.0, 0.0])) == Quaternion.identity()
    assert compat.quaternion_from_wire("wxyz") == Quaternion.identity()


def test_compat_coerce_vector_tolerates_missing_keys():
    assert compat.coerce_vector({"x": 1.0}) == Vector3(1.0, 0.0, 0.0)
    assert compat.coerce_vector(None) == Vector3()
    assert compat.coerce_vector([1, 2, 3]) == Vector3(1.0, 2.0, 3.0)


def test_compat_rejects_non_finite_numbers_as_defaults():
    assert compat.coerce_vector({"x": float("nan"), "y": 2.0}) == Vector3(0.0, 2.0, 0.0)


# --- joint types ------------------------------------------------------------


def test_joint_type_parsing_matches_the_core():
    assert joint_type_from_string(" Revolute ") is JointType.REVOLUTE
    assert joint_type_from_string("PRISMATIC") is JointType.PRISMATIC
    assert joint_type_from_string("floating") is JointType.UNSUPPORTED
    assert joint_type_from_string("") is JointType.UNSUPPORTED
    assert JointType.REVOLUTE.is_actuated
    assert not JointType.FIXED.is_actuated


# --- trees and poses --------------------------------------------------------


def test_tree_exposes_frames_and_base():
    tree = RobotTree(two_link_arm())
    assert tree.errors == ()
    assert tree.base_frame == "base_link"
    assert tree.frames == ("base_link", "forearm", "upper_arm", "wrist_camera")
    assert tree.is_usable
    assert tree.is_articulated


def test_frame_pose_composes_the_chain():
    tree = RobotTree(two_link_arm())
    pose = tree.frame_pose(
        "forearm", joint_positions={"shoulder": math.pi / 2, "elbow": 0.0}
    )
    assert pose.available
    assert math.isclose(pose.transform.translation.y, 1.0, abs_tol=1e-12)
    assert math.isclose(pose.transform.translation.z, 1.0, abs_tol=1e-12)


def test_missing_joint_state_is_reported_not_guessed():
    tree = RobotTree(two_link_arm())
    pose = tree.frame_pose("forearm", joint_positions={"shoulder": 0.3})
    assert not pose.available
    assert pose.transform is None
    assert pose.missing_joints == ("elbow",)


def test_an_unknown_frame_raises():
    tree = RobotTree(two_link_arm())
    with pytest.raises(GeometryError) as caught:
        tree.frame_pose("nope")
    assert caught.value.code is ErrorCode.UNKNOWN_FRAME
    assert caught.value.subject == "nope"


def test_resolve_chain_reports_the_path_and_the_joints_it_needs():
    tree = RobotTree(two_link_arm())

    camera = tree.resolve_chain("wrist_camera")
    # Root-side first, so a caller can compose along it without reversing.
    assert camera.joints == ("shoulder", "elbow")
    assert camera.sensor_name == "wrist_camera"
    # Sorted, which is a different order from the chain: the two are not the
    # same list wearing different names.
    assert camera.required_joints == ("elbow", "shoulder")

    link = tree.resolve_chain("upper_arm")
    assert link.joints == ("shoulder",)
    assert link.sensor_name is None
    assert link.required_joints == ("shoulder",)

    base = tree.resolve_chain("base_link")
    assert base.joints == ()
    assert base.required_joints == ()


def test_resolve_chain_names_a_mimic_source_not_the_mimic_itself():
    description = two_link_arm()
    joints = [
        *description.joints,
        JointDescription(
            name="follower",
            parent_link="forearm",
            child_link="tip",
            type=JointType.REVOLUTE,
            mimic=MimicSpec(source_joint="elbow", multiplier=-1.0),
        ),
    ]
    tree = RobotTree(
        RobotDescription([*description.links, "tip"], joints, description.sensors)
    )

    chain = tree.resolve_chain("tip")
    assert chain.joints == ("shoulder", "elbow", "follower")
    # "follower" is actuated but its own position is never published, so what a
    # caller must report is "elbow" -- named once, not twice.
    assert chain.required_joints == ("elbow", "shoulder")


def test_resolve_chain_refuses_a_link_with_two_parent_joints():
    description = two_link_arm()
    joints = [
        *description.joints,
        JointDescription(
            name="rogue",
            parent_link="base_link",
            child_link="forearm",
            type=JointType.FIXED,
        ),
    ]
    tree = RobotTree(RobotDescription(description.links, joints, description.sensors))

    # "forearm" would resolve perfectly well through the first joint. Which one
    # wins is an artifact of description order, so a pose derived from it would
    # be a guess wearing the clothes of a measurement.
    for frame in ("forearm", "wrist_camera"):
        with pytest.raises(GeometryError) as caught:
            tree.resolve_chain(frame)
        assert caught.value.code is ErrorCode.AMBIGUOUS_PARENT

    # Base telemetry is deliberately unaffected.
    assert tree.resolve_chain("base_link").joints == ()


def test_resolve_chain_raises_for_an_unknown_frame():
    tree = RobotTree(two_link_arm())
    with pytest.raises(GeometryError) as caught:
        tree.resolve_chain("nope")
    assert caught.value.code is ErrorCode.UNKNOWN_FRAME
    assert caught.value.subject == "nope"


def test_frame_poses_returns_failures_instead_of_aborting_the_batch():
    tree = RobotTree(two_link_arm())
    results = tree.frame_poses(
        ["base_link", "forearm", "nope"],
        joint_positions={"shoulder": 0.0, "elbow": 0.0},
    )
    assert results["base_link"].available
    assert results["forearm"].available
    assert isinstance(results["nope"], GeometryError)


def test_a_mimic_joint_needs_its_source():
    description = RobotDescription(
        links=["palm", "left_finger", "right_finger"],
        joints=[
            JointDescription(
                "left_finger_joint",
                "palm",
                "left_finger",
                JointType.PRISMATIC,
                axis=Vector3(1, 0, 0),
            ),
            JointDescription(
                "right_finger_joint",
                "palm",
                "right_finger",
                JointType.PRISMATIC,
                axis=Vector3(1, 0, 0),
                mimic=MimicSpec("left_finger_joint", -1.0, 0.01),
            ),
        ],
    )
    tree = RobotTree(description)
    pose = tree.frame_pose("right_finger", joint_positions={"left_finger_joint": 0.02})
    assert pose.available
    assert math.isclose(pose.transform.translation.x, -0.01, abs_tol=1e-12)

    unsatisfied = tree.frame_pose(
        "right_finger", joint_positions={"right_finger_joint": 0.02}
    )
    assert not unsatisfied.available
    assert unsatisfied.missing_joints == ("left_finger_joint",)


def test_a_degenerate_joint_origin_is_collected_not_raised():
    description = two_link_arm()
    broken = list(description.joints)
    broken[1] = JointDescription(
        name="elbow",
        parent_link="upper_arm",
        child_link="forearm",
        type=JointType.REVOLUTE,
        origin=Transform(Vector3(1, 0, 0), Quaternion(x=0, y=0, z=0, w=0)),
        axis=Vector3(0, 1, 0),
    )
    tree = RobotTree(RobotDescription(description.links, broken, description.sensors))
    codes = [error.code for error in tree.errors]
    assert ErrorCode.INVALID_JOINT_POSE in codes
    # The rest of the robot still resolves.
    assert tree.frame_pose("upper_arm", joint_positions={"shoulder": 0.0}).available


def test_the_base_transform_is_applied():
    tree = RobotTree(two_link_arm())
    base = Transform(Vector3(10, 0, 0), quat.from_yaw(math.pi))
    positions = {"shoulder": 0.0, "elbow": 0.0}
    at_origin = tree.frame_pose("forearm", joint_positions=positions)
    at_base = tree.frame_pose("forearm", base=base, joint_positions=positions)
    expected = tf.compose(base, at_origin.transform)
    assert math.isclose(
        at_base.transform.translation.x, expected.translation.x, abs_tol=1e-12
    )
    assert math.isclose(
        at_base.transform.translation.y, expected.translation.y, abs_tol=1e-12
    )


# --- lifetime ---------------------------------------------------------------


def test_a_tree_survives_the_description_it_was_built_from():
    # The core copies what it needs, so dropping the description must not
    # invalidate the tree. Getting this wrong would read freed memory.
    tree = RobotTree(two_link_arm())
    gc.collect()
    assert tree.frame_pose("base_link").available


def test_many_trees_and_poses_do_not_leak_handles():
    # Not a memory assertion -- a crash or a corrupted result under repetition
    # is what an unbalanced destroy actually looks like from Python.
    for _ in range(200):
        tree = RobotTree(two_link_arm())
        pose = tree.frame_pose(
            "forearm", joint_positions={"shoulder": 0.1, "elbow": 0.2}
        )
        assert pose.available
    gc.collect()


def test_core_version_is_reported():
    assert core_version().count(".") == 2


def test_core_version_gate_pins_the_minor_and_floors_the_patch():
    from cyberwave_geometry import _native

    major, minor, patch = _native.REQUIRED_CORE_MINIMUM
    assert (major, minor) == _native.REQUIRED_CORE_VERSION
    assert _native._core_version_accepted((major, minor, patch))
    assert _native._core_version_accepted((major, minor, patch + 1))
    assert not _native._core_version_accepted((major, minor, patch - 1))
    assert not _native._core_version_accepted((major, minor + 1, 0))
    assert not _native._core_version_accepted((major, minor - 1, patch + 1))
    assert not _native._core_version_accepted((major + 1, minor, patch))
    # The loaded core passed the gate on import.
    loaded = tuple(int(part) for part in core_version().split("."))
    assert _native._core_version_accepted(loaded)


def test_compat_passes_an_already_built_quaternion_through():
    # A caller that resolved xyzw-vs-wxyz itself should not have to round-trip
    # through a dict to reach the lenient normalization.
    original = Quaternion.from_xyzw([0.0, 0.0, 0.3826834, 0.9238795])
    assert compat.coerce_quaternion(original) is original
    normalized = compat.normalize_quaternion_or_identity(original)
    assert math.isclose(normalized.norm, 1.0, abs_tol=1e-12)


@pytest.mark.parametrize("pitch", [math.pi / 2 - 1e-7, -math.pi / 2 + 1e-7])
def test_to_rpy_keeps_the_roll_of_an_attitude_merely_near_the_pole(pitch):
    """1e-7 rad off vertical is not gimbal lock, and must not be read as it.

    Not in the golden suite: float32 cannot represent this roll at all, so it is
    pinned per language instead. See the note in ``tests/golden_ops.cpp``.
    """
    original = quat.from_rpy(0.7, pitch, -1.2)
    recovered = quat.to_rpy(original)
    assert recovered.roll == pytest.approx(0.7, abs=1e-8)
    assert recovered.pitch == pytest.approx(pitch, abs=1e-8)
    assert recovered.yaw == pytest.approx(-1.2, abs=1e-8)
    # to_yaw promises to equal to_rpy(q).yaw everywhere, this band included.
    assert quat.to_yaw(original) == pytest.approx(recovered.yaw, abs=1e-12)


@pytest.mark.parametrize("pole", [math.pi / 2, -math.pi / 2])
@pytest.mark.parametrize(
    "offset", [0.0, 1e-16, 1e-15, 1e-14, 3e-14, 1e-13, 1e-12, 3e-12, 1e-11, 1e-10, 1e-9]
)
def test_to_rpy_rebuilds_the_rotation_at_every_distance_from_the_pole(pole, offset):
    """The split rebuilds its quaternion to rounding however close to vertical.

    Read off the rotation matrix, roll and yaw each carried an error of
    ~1e-16 / cos(pitch): 3.5e-4 of rotation just outside the old 1e-12 pole
    test, still 3.6e-6 at 1e-10 rad -- where an 11-digit URDF pitch such as
    1.57079632679 lands. Below the pole tolerance the roll is dropped, which
    costs at most the distance to the pole itself.
    """
    pitch = pole - math.copysign(offset, pole)
    for roll, yaw in ((0.3, 1.2), (-2.9, 0.4), (1.7, -3.0)):
        original = quat.from_rpy(roll, pitch, yaw)
        recovered = quat.to_rpy(original)
        rebuilt = quat.from_rpy(recovered.roll, recovered.pitch, recovered.yaw)
        sign = (
            1.0
            if rebuilt.w * original.w
            + rebuilt.x * original.x
            + rebuilt.y * original.y
            + rebuilt.z * original.z
            >= 0
            else -1.0
        )
        for axis in ("w", "x", "y", "z"):
            assert sign * getattr(rebuilt, axis) == pytest.approx(
                getattr(original, axis), abs=3e-14
            )
        assert quat.to_yaw(original) == recovered.yaw


def _bits(value: float) -> tuple[float, bool]:
    return value, math.copysign(1.0, value) < 0


_SIGN_CASES = [
    # The identity and the half turns, whose zeros negation turns into -0.0.
    Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
    Quaternion(x=0.0, y=0.0, z=0.0, w=-1.0),
    Quaternion(x=0.0, y=1.0, z=0.0, w=0.0),
    Quaternion(x=0.0, y=0.0, z=1.0, w=0.0),
    # w == 0 with leading zeros of either sign, where "w >= 0" alone would not
    # pick one of the pair.
    Quaternion(x=1.0, y=0.0, z=0.0, w=0.0),
    Quaternion(x=-0.0, y=0.6, z=-0.8, w=0.0),
    Quaternion(x=0.0, y=-0.0, z=-1.0, w=-0.0),
    Quaternion(x=0.5, y=0.5, z=0.5, w=-0.5),
    quat.from_rpy(0.4, -0.5, 0.6),
    quat.from_rpy(-2.9, math.pi / 2, 3.0),
    quat.from_rpy(0.4, -math.pi / 2 + 1e-13, -3.0),
    quat.from_rpy(1.7, math.pi / 2 - 1e-9, math.pi),
]


@pytest.mark.parametrize("q", _SIGN_CASES)
def test_to_rpy_of_a_quaternion_and_its_negation_are_bit_identical(q):
    """q and -q are one rotation, so a URDF synced from either stores one rpy.

    The matrix route was quadratic in q and so blind to the sign; the
    half-angle split is linear in it and rests on the core picking one sign.
    """
    a, yaw = quat.to_rpy(q), quat.to_yaw(q)
    # -q, and every way of signing the zeros of q and -q: +0.0 and -0.0 are
    # one value, so one rotation, and must store the same digits.
    for sign in (1.0, -1.0):
        for zero_signs in range(16):
            parts = {}
            for bit, axis in enumerate(("x", "y", "z", "w")):
                value = sign * getattr(q, axis)
                if value == 0.0:
                    value = -0.0 if zero_signs >> bit & 1 else 0.0
                parts[axis] = value
            variant = Quaternion(**parts)
            b = quat.to_rpy(variant)
            for axis in ("roll", "pitch", "yaw"):
                assert _bits(getattr(a, axis)) == _bits(getattr(b, axis)), (
                    variant,
                    axis,
                )
            assert _bits(yaw) == _bits(quat.to_yaw(variant)), variant


def test_to_rpy_of_the_identity_is_positive_zero_whichever_sign_it_came_in():
    angles = quat.to_rpy(Quaternion(x=-0.0, y=0.0, z=-0.0, w=-1.0))
    for axis in ("roll", "pitch", "yaw"):
        assert _bits(getattr(angles, axis)) == (0.0, False), axis
