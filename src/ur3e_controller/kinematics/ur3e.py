"""Pure-Python UR3e forward/inverse kinematics using the standard UR DH table."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from ..units import Joints, PoseMm, joints

Matrix = list[list[float]]
Vector = tuple[float, float, float]

_EPS = 1e-9
_UR_ALPHA = (math.pi / 2.0, 0.0, 0.0, math.pi / 2.0, -math.pi / 2.0, 0.0)


def _check_values(values: Sequence[float], count: int, label: str) -> tuple[float, ...]:
    if len(values) != count:
        raise ValueError(f"{label} must contain exactly {count} values")
    result = tuple(float(value) for value in values)
    if any(not math.isfinite(value) for value in result):
        raise ValueError(f"{label} contains a non-finite value")
    return result


def _check_six(values: Sequence[float], label: str) -> tuple[float, ...]:
    return _check_values(values, 6, label)


@dataclass(frozen=True, slots=True)
class DhParameters:
    """Six-axis DH table in metres and radians with zero theta offsets.

    The closed-form inverse kinematics assumes the standard UR link twist
    sequence, so only link lengths and offsets (a and d) may vary.
    """

    a: tuple[float, ...]
    d: tuple[float, ...]
    alpha: tuple[float, ...]

    def __post_init__(self) -> None:
        a = _check_six(self.a, "dh a")
        d = _check_six(self.d, "dh d")
        alpha = _check_six(self.alpha, "dh alpha")
        if any(abs(value - expected) > 1e-9 for value, expected in zip(alpha, _UR_ALPHA)):
            raise ValueError("dh alpha must match the standard UR kinematic structure")
        if any(a[index] != 0.0 for index in (0, 3, 4, 5)):
            raise ValueError("dh a[0], a[3], a[4] and a[5] must be zero for UR inverse kinematics")
        if any(d[index] != 0.0 for index in (1, 2)):
            raise ValueError("dh d[1] and d[2] must be zero for UR inverse kinematics")
        if a[1] == 0.0 or a[2] == 0.0:
            raise ValueError("dh a[1] and a[2] must be non-zero link lengths")
        object.__setattr__(self, "a", a)
        object.__setattr__(self, "d", d)
        object.__setattr__(self, "alpha", alpha)


UR3E_DH = DhParameters(
    a=(0.0, -0.24365, -0.21325, 0.0, 0.0, 0.0),
    d=(0.15185, 0.0, 0.0, 0.13105, 0.08535, 0.0921),
    alpha=_UR_ALPHA,
)


@dataclass(frozen=True, slots=True)
class TcpParameters:
    """TCP offset relative to the tool flange (DH frame 6).

    Fields follow PolyScope's TCP Offset dialog: position in millimetres and
    RX/RY/RZ as a rotation-vector (axis-angle) in degrees.
    """

    name: str = "Tool_flange"
    offset_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rotation_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("tcp name must be a non-empty string")
        offset = _check_values(self.offset_mm, 3, "tcp offset_mm")
        rotation = _check_values(self.rotation_deg, 3, "tcp rotation_deg")
        object.__setattr__(self, "offset_mm", offset)
        object.__setattr__(self, "rotation_deg", rotation)


UR3E_TCP = TcpParameters()


def _matmul(left: Matrix, right: Matrix) -> Matrix:
    return [
        [sum(left[row][k] * right[k][col] for k in range(len(right))) for col in range(len(right[0]))]
        for row in range(len(left))
    ]


def _transpose(matrix: Matrix) -> Matrix:
    return [[matrix[row][col] for row in range(len(matrix))] for col in range(len(matrix[0]))]


def _identity() -> Matrix:
    return [[1.0 if row == col else 0.0 for col in range(4)] for row in range(4)]


def _dh_transform(theta: float, d: float, a: float, alpha: float) -> Matrix:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return [
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rz(angle: float) -> Matrix:
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def _rx(angle: float) -> Matrix:
    c, s = math.cos(angle), math.sin(angle)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def _matmul3(left: Matrix, right: Matrix) -> Matrix:
    return [
        [sum(left[row][k] * right[k][col] for k in range(3)) for col in range(3)]
        for row in range(3)
    ]


def _transpose3(matrix: Matrix) -> Matrix:
    return [[matrix[row][col] for row in range(3)] for col in range(3)]


def _rotation_vector_to_matrix(vector: Sequence[float]) -> Matrix:
    x, y, z = _check_values(vector, 3, "rotation vector")
    angle = math.sqrt(x * x + y * y + z * z)
    if angle < 1e-12:
        return [[1.0, -z, y], [z, 1.0, -x], [-y, x, 1.0]]
    kx, ky, kz = x / angle, y / angle, z / angle
    c, s = math.cos(angle), math.sin(angle)
    c1 = 1.0 - c
    return [
        [kx * kx * c1 + c, kx * ky * c1 - kz * s, kx * kz * c1 + ky * s],
        [ky * kx * c1 + kz * s, ky * ky * c1 + c, ky * kz * c1 - kx * s],
        [kz * kx * c1 - ky * s, kz * ky * c1 + kx * s, kz * kz * c1 + c],
    ]


def _rotation_matrix_to_vector(rotation: Matrix) -> Vector:
    """Convert a rotation matrix to an axis-angle vector without pi singularities."""
    r = rotation
    trace = r[0][0] + r[1][1] + r[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (r[2][1] - r[1][2]) / s
        qy = (r[0][2] - r[2][0]) / s
        qz = (r[1][0] - r[0][1]) / s
    elif r[0][0] > r[1][1] and r[0][0] > r[2][2]:
        s = math.sqrt(1.0 + r[0][0] - r[1][1] - r[2][2]) * 2.0
        qw = (r[2][1] - r[1][2]) / s
        qx = 0.25 * s
        qy = (r[0][1] + r[1][0]) / s
        qz = (r[0][2] + r[2][0]) / s
    elif r[1][1] > r[2][2]:
        s = math.sqrt(1.0 + r[1][1] - r[0][0] - r[2][2]) * 2.0
        qw = (r[0][2] - r[2][0]) / s
        qx = (r[0][1] + r[1][0]) / s
        qy = 0.25 * s
        qz = (r[1][2] + r[2][1]) / s
    else:
        s = math.sqrt(1.0 + r[2][2] - r[0][0] - r[1][1]) * 2.0
        qw = (r[1][0] - r[0][1]) / s
        qx = (r[0][2] + r[2][0]) / s
        qy = (r[1][2] + r[2][1]) / s
        qz = 0.25 * s
    if qw < 0.0:
        qw, qx, qy, qz = -qw, -qx, -qy, -qz
    vector_norm = math.sqrt(qx * qx + qy * qy + qz * qz)
    if vector_norm < 1e-12:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(vector_norm, qw)
    scale = angle / vector_norm
    return (qx * scale, qy * scale, qz * scale)


def _forward_transforms(q: Sequence[float], dh: DhParameters) -> tuple[Matrix, ...]:
    transform = _identity()
    transforms = [transform]
    for theta, d, a, alpha in zip(q, dh.d, dh.a, dh.alpha):
        transform = _matmul(transform, _dh_transform(theta, d, a, alpha))
        transforms.append(transform)
    return tuple(transforms)


def _forward_matrix(q: Sequence[float], dh: DhParameters) -> Matrix:
    return _forward_transforms(q, dh)[-1]


def _tcp_transform(tcp: TcpParameters) -> Matrix:
    rotation = _rotation_vector_to_matrix(tuple(math.radians(value) for value in tcp.rotation_deg))
    return [
        [rotation[0][0], rotation[0][1], rotation[0][2], tcp.offset_mm[0] / 1000.0],
        [rotation[1][0], rotation[1][1], rotation[1][2], tcp.offset_mm[1] / 1000.0],
        [rotation[2][0], rotation[2][1], rotation[2][2], tcp.offset_mm[2] / 1000.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def forward_tcp_frame(
    joint_positions: Sequence[float],
    *,
    dh: DhParameters = UR3E_DH,
    tcp: TcpParameters = UR3E_TCP,
) -> Matrix:
    """Return the homogeneous TCP transform in metres (flange * TCP offset)."""
    q = _check_six(joint_positions, "joints")
    return _matmul(_forward_matrix(q, dh), _tcp_transform(tcp))


def forward_frames(
    joint_positions: Sequence[float],
    *,
    dh: DhParameters = UR3E_DH,
) -> tuple[Matrix, ...]:
    """Return base and per-joint homogeneous transforms in metres."""
    q = _check_six(joint_positions, "joints")
    return _forward_transforms(q, dh)


def _matrix_to_pose(transform: Matrix) -> PoseMm:
    rotation = [[transform[row][col] for col in range(3)] for row in range(3)]
    rx, ry, rz = _rotation_matrix_to_vector(rotation)
    return (
        transform[0][3] * 1000.0,
        transform[1][3] * 1000.0,
        transform[2][3] * 1000.0,
        rx,
        ry,
        rz,
    )


def _pose_to_matrix(pose_mm: Sequence[float]) -> Matrix:
    pose = _check_six(pose_mm, "pose")
    rotation = _rotation_vector_to_matrix(pose[3:6])
    return [
        [rotation[0][0], rotation[0][1], rotation[0][2], pose[0] / 1000.0],
        [rotation[1][0], rotation[1][1], rotation[1][2], pose[1] / 1000.0],
        [rotation[2][0], rotation[2][1], rotation[2][2], pose[2] / 1000.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _invert_transform(transform: Matrix) -> Matrix:
    rotation = [[transform[row][col] for col in range(3)] for row in range(3)]
    transposed = _transpose3(rotation)
    translation = [transform[row][3] for row in range(3)]
    inverse_translation = [
        -sum(transposed[row][col] * translation[col] for col in range(3))
        for row in range(3)
    ]
    return [
        [transposed[0][0], transposed[0][1], transposed[0][2], inverse_translation[0]],
        [transposed[1][0], transposed[1][1], transposed[1][2], inverse_translation[1]],
        [transposed[2][0], transposed[2][1], transposed[2][2], inverse_translation[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]


def forward_kinematics(
    joint_positions: Sequence[float],
    *,
    dh: DhParameters = UR3E_DH,
    tcp: TcpParameters = UR3E_TCP,
) -> PoseMm:
    """Return TCP pose in mm + rotation-vector radians for the given DH table."""
    q = _check_six(joint_positions, "joints")
    transform = _matmul(_forward_matrix(q, dh), _tcp_transform(tcp))
    return _matrix_to_pose(transform)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _fit_to_limits(
    value: float,
    seed: float,
    bounds: tuple[float, float] | None,
) -> float | None:
    if bounds is None:
        return _wrap(value)
    low, high = bounds
    base = _wrap(value)
    center = round((seed - base) / (2.0 * math.pi))
    candidates = []
    for shift in (center - 1, center, center + 1):
        candidate = base + shift * 2.0 * math.pi
        if low - 1e-12 <= candidate <= high + 1e-12:
            candidates.append(candidate)
    if not candidates:
        return None
    return min(candidates, key=lambda candidate: abs(candidate - seed))


def inverse_kinematics(
    pose_mm: Sequence[float],
    *,
    seed: Sequence[float] | None = None,
    joint_limits: Sequence[tuple[float, float]] | None = None,
    dh: DhParameters = UR3E_DH,
    tcp: TcpParameters = UR3E_TCP,
) -> Joints:
    """Solve UR3e IK analytically and return the solution nearest ``seed``.

    ``pose_mm`` is the configured TCP pose in mm + rotation-vector radians. A
    ``ValueError`` is raised when the pose is unreachable within the optional
    per-joint limits.
    """
    pose = _matrix_to_pose(
        _matmul(_pose_to_matrix(pose_mm), _invert_transform(_tcp_transform(tcp)))
    )
    current = _check_six(seed, "seed") if seed is not None else (0.0,) * 6
    bounds = None
    if joint_limits is not None:
        if len(joint_limits) != 6:
            raise ValueError("joint_limits must contain exactly six (low, high) pairs")
        bounds = tuple((float(low), float(high)) for low, high in joint_limits)

    d1, d4, d5, d6 = dh.d[0], dh.d[3], dh.d[4], dh.d[5]
    a2, a3 = dh.a[1], dh.a[2]
    p = [pose[0] / 1000.0, pose[1] / 1000.0, pose[2] / 1000.0]
    rotation = _rotation_vector_to_matrix(pose[3:6])
    z6 = [rotation[row][2] for row in range(3)]
    p05 = [p[row] - d6 * z6[row] for row in range(3)]
    r_squared = p05[0] * p05[0] + p05[1] * p05[1]
    discriminant = r_squared - d4 * d4
    if discriminant < -1e-7:
        raise ValueError("target pose is outside the UR3e workspace")

    wrist_radius = math.sqrt(max(0.0, discriminant))
    candidates: list[tuple[float, float, float, float, float, float]] = []
    for wrist_sign in (1.0, -1.0):
        wrist_x = wrist_sign * wrist_radius
        if r_squared < 1e-12:
            continue
        c1 = (wrist_x * p05[0] - d4 * p05[1]) / r_squared
        s1 = (wrist_x * p05[1] + d4 * p05[0]) / r_squared
        q1 = math.atan2(s1, c1)
        r01 = _matmul3(_rz(q1), _rx(math.pi / 2.0))
        v = (p05[0], p05[1], p05[2] - d1)
        w = (
            sum(r01[row][0] * v[row] for row in range(3)),
            sum(r01[row][1] * v[row] for row in range(3)),
            sum(r01[row][2] * v[row] for row in range(3)),
        )
        m = _matmul3(_transpose3(r01), rotation)
        c5 = max(-1.0, min(1.0, m[2][2]))
        s5_magnitude = math.sqrt(max(0.0, 1.0 - c5 * c5))
        for s5_sign in (1.0, -1.0):
            s5 = s5_sign * s5_magnitude
            q5 = math.atan2(s5, c5)
            if abs(s5) < 1e-7:
                q6 = 0.0
            else:
                q6 = math.atan2(-m[2][1] / s5, m[2][0] / s5)
            p45_56 = _matmul3(_matmul3(_rz(q5), _rx(-math.pi / 2.0)), _rz(q6))
            q_matrix = _matmul3(_matmul3(m, _transpose3(p45_56)), _rx(-math.pi / 2.0))
            q234 = math.atan2(q_matrix[1][0], q_matrix[0][0])
            x = w[0] - d5 * math.sin(q234)
            y = w[1] + d5 * math.cos(q234)
            c3 = (x * x + y * y - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)
            if c3 < -1.0 - 1e-7 or c3 > 1.0 + 1e-7:
                continue
            c3 = max(-1.0, min(1.0, c3))
            for elbow_sign in (1.0, -1.0):
                q3 = elbow_sign * math.acos(c3)
                q2 = math.atan2(y, x) - math.atan2(a3 * math.sin(q3), a2 + a3 * math.cos(q3))
                q4 = q234 - q2 - q3
                raw = (q1, q2, q3, q4, q5, q6)
                fitted: list[float] = []
                for index, value in enumerate(raw):
                    fitted_value = _fit_to_limits(
                        value,
                        current[index],
                        bounds[index] if bounds is not None else None,
                    )
                    if fitted_value is None:
                        break
                    fitted.append(fitted_value)
                if len(fitted) == 6:
                    candidates.append((
                        fitted[0], fitted[1], fitted[2], fitted[3], fitted[4], fitted[5]
                    ))

    if not candidates:
        raise ValueError("target pose is unreachable within the joint limits")
    best = min(
        candidates,
        key=lambda candidate: sum(
            math.atan2(
                math.sin(candidate[index] - current[index]),
                math.cos(candidate[index] - current[index]),
            )
            ** 2
            for index in range(6)
        ),
    )
    return joints(best)


def interpolate_pose(start: Sequence[float], end: Sequence[float], fraction: float) -> PoseMm:
    """Linearly interpolate translation and geodesically interpolate rotation."""
    start_pose = _check_six(start, "start pose")
    end_pose = _check_six(end, "end pose")
    if not math.isfinite(fraction):
        raise ValueError("fraction must be finite")
    t = min(1.0, max(0.0, float(fraction)))
    if t <= 0.0:
        return tuple(start_pose)  # type: ignore[return-value]
    if t >= 1.0:
        return tuple(end_pose)  # type: ignore[return-value]
    position = tuple(start_pose[index] + (end_pose[index] - start_pose[index]) * t for index in range(3))
    rotation_start = _rotation_vector_to_matrix(start_pose[3:6])
    rotation_end = _rotation_vector_to_matrix(end_pose[3:6])
    relative = _matmul3(rotation_end, _transpose3(rotation_start))
    delta = _rotation_matrix_to_vector(relative)
    rotated = _matmul3(
        _rotation_vector_to_matrix(tuple(component * t for component in delta)),
        rotation_start,
    )
    rx, ry, rz = _rotation_matrix_to_vector(rotated)
    return (position[0], position[1], position[2], rx, ry, rz)
