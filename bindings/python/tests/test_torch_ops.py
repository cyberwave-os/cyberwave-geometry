"""The batched torch kernels agree with the scalar C++ core.

``cyberwave_geometry.torch`` exists because the scalar core cannot be called
once per environment in an RL rollout. That is a performance argument, not a
licence to compute something different: these tests replay the same
``golden/geometry_golden.json`` the C++ suite and the ctypes binding are checked
against, one batch entry per golden case, so the two paths are held to one
answer.

Where they legitimately differ -- gimbal lock, and the strict-versus-clamped
handling of degenerate input -- the difference is asserted explicitly rather
than skipped.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

torch = pytest.importorskip("torch", reason="cyberwave_geometry.torch needs torch")

from cyberwave_geometry import torch as cwt  # noqa: E402

GOLDEN_PATH = Path(__file__).resolve().parents[3] / "golden" / "geometry_golden.json"
DEVICES = ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
DTYPES = [torch.float32, torch.float64]

#: float64 matches the core to well below the golden tolerance; float32 carries
#: about seven digits, so it gets a tolerance that reflects that rather than a
#: pretence of agreement it cannot deliver.
TOLERANCE = {torch.float64: 1e-12, torch.float32: 2e-6}


@pytest.fixture(scope="module")
def golden() -> dict:
    assert GOLDEN_PATH.exists(), f"{GOLDEN_PATH} is missing"
    return json.loads(GOLDEN_PATH.read_text())


def _quat(data: dict) -> list[float]:
    return [data["w"], data["x"], data["y"], data["z"]]


def _vec(data: dict) -> list[float]:
    return [data["x"], data["y"], data["z"]]


def _cases(golden: dict, op: str) -> list[dict]:
    """Golden cases for one op that the torch kernels are expected to match.

    Only ``status: ok`` ones. A degenerate input is an *error* in the strict
    scalar core and a clamped value in the tensor kernels -- a batch cannot
    raise for one lane -- so those cases are covered separately below.
    """
    return [
        c for c in golden["cases"] if c["op"] == op and c["expect"]["status"] == "ok"
    ]


# --- golden parity, batched -------------------------------------------------


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_mul_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_multiply")
    assert cases, "no quat_multiply cases in the golden file"
    a = torch.tensor(
        [_quat(c["input"]["a"]) for c in cases], device=device, dtype=dtype
    )
    b = torch.tensor(
        [_quat(c["input"]["b"]) for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    assert torch.allclose(cwt.quat_mul(a, b), expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_conjugate_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_conjugate")
    q = torch.tensor(
        [_quat(c["input"]["q"]) for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    assert torch.allclose(cwt.quat_conjugate(q), expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_inv_matches_the_scalar_core(golden, device, dtype):
    # Includes the golden file's non-unit case: the inverse divides by |q|^2,
    # it does not assume a unit quaternion the way the conjugate would.
    cases = _cases(golden, "quat_inverse")
    assert cases, "no quat_inverse cases in the golden file"
    q = torch.tensor(
        [_quat(c["input"]["q"]) for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    assert torch.allclose(cwt.quat_inv(q), expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_from_euler_xyz_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_from_rpy")
    assert cases, "no quat_from_rpy cases in the golden file"
    angles = torch.tensor(
        [[c["input"]["roll"], c["input"]["pitch"], c["input"]["yaw"]] for c in cases],
        device=device,
        dtype=dtype,
    )
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    result = cwt.quat_from_euler_xyz(angles[:, 0], angles[:, 1], angles[:, 2])
    assert torch.allclose(result, expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_from_axis_angle_matches_the_scalar_core(golden, device, dtype):
    # Includes an unnormalized axis and a full turn (w = -1, not +1).
    cases = _cases(golden, "quat_from_axis_angle")
    assert cases, "no quat_from_axis_angle cases in the golden file"
    axis = torch.tensor(
        [_vec(c["input"]["axis"]) for c in cases], device=device, dtype=dtype
    )
    angle = torch.tensor(
        [c["input"]["angle"] for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    assert torch.allclose(
        cwt.quat_from_axis_angle(axis, angle), expected, atol=TOLERANCE[dtype]
    )


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_euler_round_trip_through_the_kernels(device, dtype):
    angles = torch.tensor(
        [[0.3, -0.4, 1.2], [-2.5, 0.9, 3.0], [0.0, 0.0, 0.0]],
        device=device,
        dtype=dtype,
    )
    q = cwt.quat_from_euler_xyz(angles[:, 0], angles[:, 1], angles[:, 2])
    assert torch.allclose(cwt.quat_to_euler_xyz(q), angles, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_normalize_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_normalize")
    q = torch.tensor(
        [_quat(c["input"]["q"]) for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    assert torch.allclose(cwt.quat_normalize(q), expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_rotate_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_rotate")
    # The golden op normalizes first; the tensor kernel assumes a unit
    # quaternion, so the normalize is done here rather than inside the hot loop.
    q = cwt.quat_normalize(
        torch.tensor(
            [_quat(c["input"]["q"]) for c in cases], device=device, dtype=dtype
        )
    )
    v = torch.tensor([_vec(c["input"]["v"]) for c in cases], device=device, dtype=dtype)
    expected = torch.tensor(
        [_vec(c["expect"]["vector"]) for c in cases], device=device, dtype=dtype
    )
    assert torch.allclose(cwt.quat_rotate(q, v), expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_to_matrix_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_to_matrix")
    q = torch.tensor(
        [_quat(c["input"]["q"]) for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [c["expect"]["matrix"] for c in cases], device=device, dtype=dtype
    ).reshape(-1, 3, 3)
    assert torch.allclose(cwt.quat_to_matrix(q), expected, atol=TOLERANCE[dtype])


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_from_matrix_matches_the_scalar_core(golden, device, dtype):
    cases = _cases(golden, "quat_from_matrix")
    m = torch.tensor(
        [c["input"]["matrix"] for c in cases], device=device, dtype=dtype
    ).reshape(-1, 3, 3)
    expected = torch.tensor(
        [_quat(c["expect"]["quaternion"]) for c in cases], device=device, dtype=dtype
    )
    # q and -q are the same rotation and the two implementations pick the sign
    # by different rules, so compare canonicalized.
    assert torch.allclose(
        cwt.quat_unique(cwt.quat_from_matrix(m)),
        cwt.quat_unique(expected),
        atol=TOLERANCE[dtype],
    )


@pytest.mark.parametrize("axis", [1, 2, 3])
def test_quat_from_matrix_preserves_exact_half_turns(axis):
    """A zero skew term must not erase an exact 180-degree rotation."""
    q = torch.zeros((1, 4), dtype=torch.float64)
    q[0, axis] = 1.0
    matrix = cwt.quat_to_matrix(q)
    recovered = cwt.quat_from_matrix(matrix)

    assert torch.isfinite(recovered).all()
    assert torch.allclose(cwt.quat_to_matrix(recovered), matrix, atol=1e-12)
    assert torch.allclose(recovered.abs(), q.abs(), atol=1e-12)


@pytest.mark.parametrize("device", DEVICES)
def test_quat_from_matrix_handles_exact_half_turns(device):
    """Symmetric 180-degree matrices must keep their axis and remain unit."""
    axes = torch.tensor(
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 2.0, 3.0]],
        device=device,
        dtype=torch.float64,
    )
    axes = axes / axes.norm(dim=-1, keepdim=True)
    identity = torch.eye(3, device=device, dtype=torch.float64).expand(4, 3, 3)
    matrices = 2.0 * axes.unsqueeze(-1) * axes.unsqueeze(-2) - identity

    recovered = cwt.quat_from_matrix(matrices)
    assert torch.allclose(
        recovered.norm(dim=-1),
        torch.ones(4, device=device, dtype=torch.float64),
        atol=1e-12,
    )
    assert torch.allclose(cwt.quat_to_matrix(recovered), matrices, atol=1e-12)


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_quat_to_euler_matches_the_scalar_core(golden, device, dtype):
    """Every case, gimbal lock included -- the two paths agree everywhere."""
    cases = _cases(golden, "quat_to_rpy")
    assert cases, "no quat_to_rpy cases in the golden file"
    # Handed to the kernel raw, the golden file's non-unit case included:
    # normalizing here would hide whether the kernel does it, which is the claim
    # under test. The scalar core normalizes, so the batched path has to too.
    q = torch.tensor(
        [_quat(c["input"]["q"]) for c in cases], device=device, dtype=dtype
    )
    expected = torch.tensor(
        [
            [c["expect"]["roll"], c["expect"]["pitch"], c["expect"]["yaw"]]
            for c in cases
        ],
        device=device,
        dtype=dtype,
    )
    assert torch.allclose(cwt.quat_to_euler_xyz(q), expected, atol=TOLERANCE[dtype])


def test_quat_to_euler_keeps_the_roll_merely_near_the_pole():
    """float64 only, and that is the point.

    The batched kernel reads the angles from the same half-angle pairs and
    decides the pole on the same tolerance as the scalar core, so 1e-7 rad off
    vertical it still returns the roll it was given. At float32 that roll is
    below what the dtype resolves, which is why this case is not in the golden
    file -- see the note in ``tests/golden_ops.cpp``.
    """
    from cyberwave_geometry import quaternion as scalar

    for pitch in (math.pi / 2 - 1e-7, -math.pi / 2 + 1e-7):
        original = scalar.from_rpy(0.7, pitch, -1.2)
        expected = scalar.to_rpy(original)
        angles = cwt.quat_to_euler_xyz(
            torch.tensor(
                [[original.w, original.x, original.y, original.z]], dtype=torch.float64
            )
        )[0]
        assert angles[0].item() == pytest.approx(expected.roll, abs=1e-12)
        assert angles[1].item() == pytest.approx(expected.pitch, abs=1e-12)
        assert angles[2].item() == pytest.approx(expected.yaw, abs=1e-12)


@pytest.mark.parametrize("pole", [math.pi / 2, -math.pi / 2])
def test_quat_to_euler_matches_the_scalar_core_at_every_distance_from_the_pole(pole):
    """float64, swept from the pole itself out to 1e-9 rad off it.

    Pins the kernel to the core's pole tolerance and to its half-angle split:
    either one drifting apart shows up here as a different roll/yaw pair, and
    a matrix-read split as a rebuilt rotation off by up to 3.5e-4.
    """
    from cyberwave_geometry import quaternion as scalar

    for offset in (
        0.0,
        1e-16,
        1e-15,
        1e-14,
        3e-14,
        1e-13,
        1e-12,
        3e-12,
        1e-11,
        1e-10,
        1e-9,
    ):
        pitch = pole - math.copysign(offset, pole)
        for roll, yaw in ((0.3, 1.2), (-2.9, 0.4), (1.7, -3.0)):
            original = scalar.from_rpy(roll, pitch, yaw)
            expected = scalar.to_rpy(original)
            angles = cwt.quat_to_euler_xyz(
                torch.tensor(
                    [[original.w, original.x, original.y, original.z]],
                    dtype=torch.float64,
                )
            )[0]
            assert angles[0].item() == pytest.approx(expected.roll, abs=1e-12), offset
            assert angles[1].item() == pytest.approx(expected.pitch, abs=1e-12), offset
            assert angles[2].item() == pytest.approx(expected.yaw, abs=1e-12), offset
            rebuilt = cwt.quat_from_euler_xyz(angles[0:1], angles[1:2], angles[2:3])[0]
            source = torch.tensor(
                [original.w, original.x, original.y, original.z], dtype=torch.float64
            )
            error = min(
                float((rebuilt - source).abs().max()),
                float((rebuilt + source).abs().max()),
            )
            assert error < 3e-14, (offset, error)


@pytest.mark.parametrize("dtype", [torch.float64, torch.float32])
def test_quat_to_euler_of_a_quaternion_and_its_negation_are_bit_identical(dtype):
    """Same sign canonicalization as the core, so -q reads q's exact bits.

    Includes w == 0 rows with leading zeros of either sign, where "w >= 0" alone
    would not pick one of the pair.
    """
    from cyberwave_geometry import Quaternion
    from cyberwave_geometry import quaternion as scalar

    rows = [
        # The identity and the half turns, whose zeros negation turns into -0.0.
        [1.0, 0.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, -0.0, 0.6, -0.8],
        [-0.0, 0.0, -0.0, -1.0],
        [-0.5, 0.5, 0.5, 0.5],
    ]
    for roll, pitch, yaw in (
        (0.4, -0.5, 0.6),
        (-2.9, math.pi / 2, 3.0),
        (0.4, -math.pi / 2 + 1e-13, -3.0),
        (1.7, math.pi / 2 - 1e-9, math.pi),
    ):
        q = scalar.from_rpy(roll, pitch, yaw)
        rows.append([q.w, q.x, q.y, q.z])
    quats = torch.tensor(rows, dtype=dtype)
    positive = cwt.quat_to_euler_xyz(quats)
    # -q, and every way of signing the zeros of q and -q: +0.0 and -0.0 are one
    # value, so one rotation, and must store the same digits.
    for sign in (1.0, -1.0):
        for zero_signs in range(16):
            bits = torch.tensor([(zero_signs >> bit) & 1 for bit in range(4)])
            zeros = torch.where(bits.bool(), -0.0, 0.0).to(dtype)
            signed = sign * quats
            variant = torch.where(signed == 0, zeros, signed)
            angles = cwt.quat_to_euler_xyz(variant)
            assert torch.equal(positive, angles), (sign, zero_signs)
            assert torch.equal(torch.signbit(positive), torch.signbit(angles)), (
                sign,
                zero_signs,
            )
    # The identity reads as all +0.0, whichever sign it came in.
    assert not torch.signbit(positive[0:2]).any()
    assert torch.equal(positive[0:2], torch.zeros(2, 3, dtype=dtype))
    if dtype == torch.float64:
        for row, angles in zip(rows, positive, strict=True):
            expected = scalar.to_rpy(Quaternion(x=row[1], y=row[2], z=row[3], w=row[0]))
            assert angles.tolist() == pytest.approx(
                [expected.roll, expected.pitch, expected.yaw], abs=1e-12
            )


def test_quat_to_euler_reconstructs_at_gimbal_lock_where_mjlab_does_not():
    """Why this kernel departs from mjlab's convention at the pole.

    The plain atan2 pair does not merely split a degenerate degree of freedom
    arbitrarily -- it returns angles that rebuild a *different* rotation.
    """
    from cyberwave_geometry import quaternion as scalar

    for pitch in (math.pi / 2, -math.pi / 2):
        original = scalar.from_rpy(0.3, pitch, 1.2)
        angles = cwt.quat_to_euler_xyz(
            torch.tensor(
                [[original.w, original.x, original.y, original.z]], dtype=torch.float64
            )
        )[0]
        assert abs(float(angles[0])) < 1e-9, "roll is attributed to yaw at the pole"

        rebuilt = scalar.from_rpy(float(angles[0]), float(angles[1]), float(angles[2]))
        assert any(
            all(
                abs(sign * getattr(rebuilt, axis) - getattr(original, axis)) < 1e-9
                for axis in ("w", "x", "y", "z")
            )
            for sign in (1.0, -1.0)
        ), "the angles must rebuild the rotation they came from"

        # The formula this replaced does not. Kept as a regression witness so a
        # future "simplification" back to the plain pair fails loudly.
        naive_roll = math.atan2(
            2.0 * (original.w * original.x + original.y * original.z),
            1.0 - 2.0 * (original.x * original.x + original.y * original.y),
        )
        assert abs(naive_roll) > 1e-3, "the naive roll is non-zero here, and wrong"


# --- behaviour the golden file cannot express -------------------------------


@pytest.mark.parametrize("device", DEVICES)
def test_broadcasting_a_pose_over_many_points(device):
    """(B, 4) applied to (B, P, 3) — the case mjlab's quat_apply cannot express
    and the reason cyberwave-rl grew its own copy."""
    quat = cwt.quat_from_z_direction(torch.tensor([[1.0, 0.0, 0.0]], device=device))
    points = torch.randn(1, 7, 3, device=device)
    rotated = cwt.quat_rotate(quat, points)
    assert rotated.shape == points.shape
    # Rotation preserves length, pointwise.
    assert torch.allclose(rotated.norm(dim=-1), points.norm(dim=-1), atol=1e-6)


@pytest.mark.parametrize("device", DEVICES)
def test_leading_dimensions_are_preserved(device):
    quat = cwt.quat_normalize(torch.randn(2, 3, 4, device=device))
    vec = torch.randn(2, 3, 3, device=device)
    assert cwt.quat_rotate(quat, vec).shape == (2, 3, 3)
    assert cwt.quat_mul(quat, quat).shape == (2, 3, 4)
    assert cwt.quat_to_matrix(quat).shape == (2, 3, 3, 3)
    assert cwt.quat_to_euler_xyz(quat).shape == (2, 3, 3)


@pytest.mark.parametrize("dtype", DTYPES)
@pytest.mark.parametrize("device", DEVICES)
def test_device_and_dtype_are_preserved(device, dtype):
    quat = cwt.quat_normalize(torch.randn(4, 4, device=device, dtype=dtype))
    for result in (
        cwt.quat_mul(quat, quat),
        cwt.quat_conjugate(quat),
        cwt.quat_to_matrix(quat),
        cwt.quat_to_euler_xyz(quat),
        cwt.quat_rotate(quat, torch.randn(4, 3, device=device, dtype=dtype)),
        cwt.quat_from_z_direction(torch.randn(4, 3, device=device, dtype=dtype)),
    ):
        assert result.dtype == dtype
        assert result.device.type == device


def test_gradients_flow_through_every_kernel():
    quat = torch.nn.functional.normalize(torch.randn(5, 4, dtype=torch.float64), dim=-1)
    quat.requires_grad_(True)
    vec = torch.randn(5, 3, dtype=torch.float64, requires_grad=True)
    angle = torch.randn(5, dtype=torch.float64, requires_grad=True)
    axis = torch.randn(5, 3, dtype=torch.float64, requires_grad=True)

    loss = (
        cwt.quat_rotate(quat, vec).sum()
        + cwt.quat_mul(quat, quat).sum()
        + cwt.quat_to_matrix(quat).sum()
        + cwt.quat_to_euler_xyz(quat).sum()
        + cwt.quat_inv(quat).sum()
        + cwt.quat_from_euler_xyz(angle, angle, angle).sum()
        + cwt.quat_from_axis_angle(axis, angle).sum()
    )
    loss.backward()
    for tensor in (quat, vec, angle, axis):
        assert tensor.grad is not None
        assert torch.isfinite(tensor.grad).all()


def test_the_degenerate_axis_lane_has_a_finite_gradient():
    # The forward value of a zero axis is asserted in
    # test_degenerate_input_clamps_instead_of_raising. vector_norm has no
    # derivative at the origin, so the backward pass through that lane is a
    # separate claim.
    axis = torch.zeros(3, 3, dtype=torch.float64, requires_grad=True)
    angle = torch.tensor([0.5, 1.0, -2.0], dtype=torch.float64)
    cwt.quat_from_axis_angle(axis, angle).sum().backward()
    assert axis.grad is not None
    assert torch.isfinite(axis.grad).all()


def test_kernels_are_scripted_and_serializable(tmp_path):
    assert cwt.jit_enabled(), "expected TorchScript-compiled kernels by default"
    path = tmp_path / "quat_mul.pt"
    torch.jit.save(cwt.quat_mul, str(path))
    loaded = torch.jit.load(str(path))
    a = cwt.quat_normalize(torch.randn(3, 4, dtype=torch.float32))
    b = cwt.quat_normalize(torch.randn(3, 4, dtype=torch.float32))
    assert torch.allclose(loaded(a, b), cwt.quat_mul(a, b))


# --- edge behaviour ---------------------------------------------------------


def test_direction_alignment_at_both_poles_and_in_between():
    directions = torch.tensor(
        [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        dtype=torch.float64,
    )
    quat = cwt.quat_from_z_direction(directions)
    # Whatever the rotation is, it must actually take +Z onto the direction.
    z_axis = torch.tensor([0.0, 0.0, 1.0], dtype=torch.float64).expand(4, 3)
    assert torch.allclose(cwt.quat_rotate(quat, z_axis), directions, atol=1e-9)
    assert torch.allclose(
        quat.norm(dim=-1), torch.ones(4, dtype=torch.float64), atol=1e-9
    )
    # Parallel is exactly identity, not merely close.
    assert torch.allclose(
        quat[0], torch.tensor([1.0, 0.0, 0.0, 0.0], dtype=torch.float64)
    )


def test_degenerate_input_clamps_instead_of_raising():
    """The scalar core raises; a batch cannot, so it clamps -- deliberately.

    One bad lane must not take down a rollout of 4096 environments, and there is
    no per-lane exception. The contract is: finite output, unit where a unit
    quaternion is promised.
    """
    zeros = torch.zeros(3, 4, dtype=torch.float64)
    assert torch.isfinite(cwt.quat_normalize(zeros)).all()
    assert torch.isfinite(
        cwt.quat_from_z_direction(torch.zeros(3, 3, dtype=torch.float64))
    ).all()
    # Where the scalar core reports invalid_quaternion / invalid_axis: the zero
    # quaternion inverts to zero, and a zero axis is the identity rotation.
    assert torch.equal(cwt.quat_inv(zeros), zeros)
    identity = torch.tensor([1.0, 0.0, 0.0, 0.0], dtype=torch.float64).expand(3, 4)
    assert torch.equal(
        cwt.quat_from_axis_angle(
            torch.zeros(3, 3, dtype=torch.float64),
            torch.tensor([0.5, 1.0, -2.0], dtype=torch.float64),
        ),
        identity,
    )


def test_a_tiny_axis_is_degenerate_only_where_the_scalar_core_says_so():
    # The axis threshold is kMinAxisNorm (1e-12), not kMinQuaternionNorm
    # (1e-9): between the two the scalar core still normalizes the axis and
    # builds the rotation, so the batch must too.
    from cyberwave_geometry import GeometryError, Vector3
    from cyberwave_geometry import quaternion as scalar

    expected = scalar.from_axis_angle(Vector3(1e-10, 0.0, 0.0), math.pi)
    quat = cwt.quat_from_axis_angle(
        torch.tensor([[1e-10, 0.0, 0.0], [1e-13, 0.0, 0.0]], dtype=torch.float64),
        torch.tensor([math.pi, math.pi], dtype=torch.float64),
    )
    assert torch.allclose(
        quat[0],
        torch.tensor(
            [expected.w, expected.x, expected.y, expected.z], dtype=torch.float64
        ),
        atol=1e-12,
    )
    # Below kMinAxisNorm the scalar core refuses; the batch lane is identity.
    with pytest.raises(GeometryError):
        scalar.from_axis_angle(Vector3(1e-13, 0.0, 0.0), math.pi)
    assert torch.equal(quat[1], torch.tensor([1.0, 0.0, 0.0, 0.0], dtype=torch.float64))


def test_quat_from_axis_angle_broadcasts_a_shared_angle():
    axis = torch.randn(5, 3, dtype=torch.float64)
    expected = cwt.quat_from_axis_angle(
        axis, torch.full((5,), 0.5, dtype=torch.float64)
    )
    for angle in (torch.tensor(0.5), torch.tensor([0.5])):
        result = cwt.quat_from_axis_angle(axis, angle.to(torch.float64))
        assert result.shape == (5, 4)
        assert torch.allclose(result, expected)


def test_quat_from_axis_angle_aligns_a_batch_angle_with_point_axes():
    # (B, P, 3) axes with a (B,) angle: one angle per batch row, shared by its
    # points, exactly as if the angle had been expanded to (B, P).
    axis = torch.randn(2, 3, 3, dtype=torch.float64)
    angle = torch.tensor([0.5, -1.25], dtype=torch.float64)
    result = cwt.quat_from_axis_angle(axis, angle)
    assert result.shape == (2, 3, 4)
    assert torch.allclose(
        result, cwt.quat_from_axis_angle(axis, angle.unsqueeze(-1).expand(2, 3))
    )


def test_quat_from_axis_angle_refuses_a_keepdim_angle():
    # A (N, 1) angle would otherwise broadcast against the axis's 3 into
    # N x N quaternions without an error.
    axis = torch.randn(4, 3, dtype=torch.float64)
    with pytest.raises((AssertionError, torch.jit.Error), match="keepdim"):
        cwt.quat_from_axis_angle(axis, torch.zeros(4, 1, dtype=torch.float64))


def test_quat_unique_canonicalizes_the_double_cover():
    quat = torch.tensor(
        [[-0.5, 0.5, 0.5, 0.5], [0.5, -0.5, -0.5, -0.5]], dtype=torch.float64
    )
    unique = cwt.quat_unique(quat)
    assert (unique[..., 0] >= 0).all()
    # Same rotation either way.
    vec = torch.randn(2, 3, dtype=torch.float64)
    assert torch.allclose(
        cwt.quat_rotate(quat, vec), cwt.quat_rotate(unique, vec), atol=1e-12
    )


def test_sampling_stays_inside_the_cone():
    axis = torch.nn.functional.normalize(
        torch.randn(512, 3, dtype=torch.float64), dim=-1
    )
    for half_angle in (0.1, math.pi / 4, math.pi / 2):
        sampled = cwt.sample_direction_in_cone(axis, half_angle, 512)
        assert torch.allclose(
            sampled.norm(dim=-1), torch.ones(512, dtype=torch.float64), atol=1e-9
        )
        cosine = (sampled * axis).sum(dim=-1)
        assert (cosine >= math.cos(half_angle) - 1e-9).all()
