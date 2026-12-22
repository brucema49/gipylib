import copy
import math
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.ins.earth_param import llh2ecef
from src.core.ins.state_index import StateIndex
from src.core.ins.transfer_matrix import rodrigues
from src.core.tc.tc_state_index import TcStateIndex
from src.core.road.road_config import RoadConfig
from src.core.road.road_constraint import RoadConstraint
from src.core.road.road_geometry import RoadFrame
from src.core.road.road_types import (
    MatchResult,
    Projection,
    RoadCandidate,
    RoadMeasurement,
)


def _rbv(pitch: float, yaw: float) -> np.ndarray:
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, -sy, cy * sp],
        [sy * cp, cy, sy * sp],
        [-sp, 0.0, cp],
    ], dtype=np.float64)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _geometry():
    lat0 = math.radians(31.2)
    lon0 = math.radians(121.5)
    frame = RoadFrame.from_llh(lat0, lon0, 0.0)
    segment = ((math.degrees(lon0), math.degrees(lat0)),
               (math.degrees(lon0), math.degrees(lat0 + 0.001)))
    a = llh2ecef(lat0, lon0, 0.0)
    b = llh2ecef(math.radians(segment[1][1]), math.radians(segment[1][0]), 0.0)
    delta_en = frame.ecef_to_enu[:2] @ (b - a)
    tangent = delta_en / np.linalg.norm(delta_en)
    normal = np.array([-tangent[1], tangent[0]])
    heading = math.atan2(float(tangent[0]), float(tangent[1]))
    return frame, segment, a, tangent, normal, heading


def _state(geometry, *, lateral_offset=8.0, heading=None,
           imu_angle=(0.07, -0.04), imu_leverarm=(1.2, -0.4, 0.6)):
    frame, _segment, a, tangent, normal, road_heading = geometry
    if heading is None:
        heading = road_heading
    desired_forward = np.array([math.sin(heading), math.cos(heading), 0.0])
    desired_right = np.array([math.cos(heading), -math.sin(heading), 0.0])
    C_b_u = np.column_stack((desired_forward, desired_right, [0.0, 0.0, -1.0]))
    C_b_e = frame.ecef_to_enu.T @ C_b_u
    point_c = a + frame.ecef_to_enu.T @ np.array([
        normal[0] * lateral_offset, normal[1] * lateral_offset, 0.0,
    ])
    lever = np.asarray(imu_leverarm, dtype=np.float64)
    return SimpleNamespace(
        pos_e=point_c - C_b_e @ lever,
        vel_e=np.zeros(3),
        C_b_e=C_b_e,
        imu_angle=np.asarray(imu_angle, dtype=np.float64),
        imu_leverarm=lever.copy(),
    )


def _measurement(geometry, state, *, rows=("lateral", "heading"),
                 mode="boundary", half_width=10.0, targets=None,
                 variances=None, timestamp=10.0):
    frame, segment, _a, tangent, normal, heading = geometry
    candidate = RoadCandidate(
        edge_id="edge-1",
        projection=Projection(
            segment_index=0, q_en=(0.0, 0.0), alpha_raw=0.5,
            offset_m=0.0, distance_m=0.0, signed_lateral_m=0.0,
            tangent_en=(float(tangent[0]), float(tangent[1])),
            normal_en=(float(normal[0]), float(normal[1])),
        ),
        q_lonlat=segment[0], heading_rad=heading, width_m=2 * half_width,
        curvature_per_m=None, junction_distance_m=100.0,
    )
    match = MatchResult(
        timestamp=timestamp, snapshot_id="snapshot-1", status="matched",
        candidate=candidate, candidate_count=1, log_score=0.0,
        score_gap=10.0, direction_gap=10.0, streak=3,
        path_edge_ids=("edge-1",), reason="",
    )
    if targets is None:
        lateral_target = math.copysign(half_width, 8.0)
        targets = tuple(
            lateral_target if row == "lateral" else heading for row in rows
        )
    if variances is None:
        variances = tuple(4.0 if row == "lateral" else math.radians(3.0) ** 2
                          for row in rows)
    return RoadMeasurement(
        generation=0, match=match, eligible_rows=rows,
        targets=tuple(targets), variances=tuple(variances), reasons=(),
        segment_lonlat=segment, frame=frame,
        normal_en=(float(normal[0]), float(normal[1])),
        half_width_m=half_width, lateral_mode=mode,
    )


def _estimator(state, si, *, P=None, x=None):
    if P is None:
        P = np.eye(si.dim, dtype=np.float64)
    if x is None:
        x = np.zeros(si.dim, dtype=np.float64)
    return SimpleNamespace(state=state, si=si, P=P, x=x)


def _residual(state, geometry, rows, targets):
    frame, _segment, a, _tangent, normal, _heading = geometry
    normal = np.asarray(normal, dtype=np.float64)
    point = state.pos_e + state.C_b_e @ state.imu_leverarm
    d = float(normal @ (frame.ecef_to_enu[:2] @ (point - a)))
    forward = state.C_b_e @ _rbv(*state.imu_angle).T @ np.array([1.0, 0.0, 0.0])
    f_en = frame.ecef_to_enu @ forward
    heading = math.atan2(float(f_en[0]), float(f_en[1]))
    values = {"lateral": d, "heading": _wrap(heading)}
    return np.array([
        values[row] - target if row == "lateral"
        else _wrap(values[row] - target)
        for row, target in zip(rows, targets)
    ], dtype=np.float64)


def _feedback_perturb(state, block, axis, eps):
    perturbed = copy.deepcopy(state)
    unit = np.zeros(3, dtype=np.float64)
    if block == "pos":
        unit[axis] = eps
        perturbed.pos_e -= unit
    elif block == "att":
        unit[axis] = eps
        perturbed.C_b_e = rodrigues(-unit) @ perturbed.C_b_e
    elif block == "imu_angle":
        perturbed.imu_angle[axis] += eps
    elif block == "imu_leverarm":
        perturbed.imu_leverarm[axis] -= eps
    else:
        raise AssertionError(block)
    return perturbed


def test_so3_vehicle_rotation_heading_uses_actual_feedback_jacobian():
    geometry = _geometry()
    state = _state(geometry, imu_angle=(0., 0.), imu_leverarm=(0., 0., 0.))
    state.vehicle_rotation_b_v = rodrigues(np.array([.17, -.08, .12]))
    state.vehicle_leverarm_b = np.array([.5, .2, -.1])
    si = TcStateIndex.from_config({"ins": {"enabled": "tc"},
                                  "vehicle_extrinsics": {"enabled": True,
                                      "estimate_rotation": True,
                                      "estimate_leverarm": True}}, "rtd")
    measurement = _measurement(geometry, state, mode="centerline")
    constraint = RoadConstraint(RoadConfig(nis_gate_1d=1e9, nis_gate_2d=1e9))
    Z, H, _ = constraint.build(_estimator(state, si), measurement).measurement
    for index, transform, eps in (
        (si.vehicle_rotation, "rotation", 1e-6),
        (si.vehicle_translation, "translation", 1e-3),
    ):
        for axis in range(3):
            delta = np.eye(3)[axis] * eps
            plus, minus = copy.deepcopy(state), copy.deepcopy(state)
            if transform == "rotation":
                plus.vehicle_rotation_b_v = rodrigues(delta) @ state.vehicle_rotation_b_v
                minus.vehicle_rotation_b_v = rodrigues(-delta) @ state.vehicle_rotation_b_v
            else:
                plus.vehicle_leverarm_b -= delta
                minus.vehicle_leverarm_b += delta
            zp = constraint.build(_estimator(plus, si), measurement).measurement[0]
            zm = constraint.build(_estimator(minus, si), measurement).measurement[0]
            np.testing.assert_allclose(H[:, index+axis], -(zp-zm)/(2*eps), atol=1e-5)


def test_h_blocks_match_actual_feedback_finite_difference():
    geometry = _geometry()
    state = _state(geometry)
    si = StateIndex.from_config({
        "ins": {"estimate_mounting_angle": 1, "estimate_imu_leverarm": 1}
    })
    measurement = _measurement(geometry, state, half_width=5.0)
    config = RoadConfig(nis_gate_1d=1e9, nis_gate_2d=1e9)
    result = RoadConstraint(config).build(
        _estimator(state, si, P=np.eye(si.dim) * 100.0), measurement
    )

    assert result.measurement is not None
    Z, H, R = result.measurement
    assert result.row_labels == ("lateral", "heading")
    assert Z.shape == (2,)
    assert H.shape == (2, si.dim)
    assert R.shape == (2, 2)

    # ECEF position is ~6e6 m; use a larger attitude step to avoid
    # subtractive cancellation when differencing the local residual.
    eps_by_block = {"pos": 1e-4, "att": 1e-4,
                    "imu_angle": 1e-7, "imu_leverarm": 1e-4}
    blocks = {
        "pos": (si.pos, 3), "att": (si.att, 3),
        "imu_angle": (si.imu_angle, 2),
        "imu_leverarm": (si.imu_leverarm, 3),
    }
    for block, (start, size) in blocks.items():
        eps = eps_by_block[block]
        for axis in range(size):
            plus = _feedback_perturb(state, block, axis, eps)
            minus = _feedback_perturb(state, block, axis, -eps)
            expected = -(
                _residual(plus, geometry, measurement.eligible_rows, measurement.targets)
                - _residual(minus, geometry, measurement.eligible_rows, measurement.targets)
            ) / (2.0 * eps)
            np.testing.assert_allclose(H[:, start + axis], expected,
                                       atol=2e-5, rtol=2e-5)

    zero_blocks = [si.vel, si.gyro_bias, si.accel_bias]
    for start in zero_blocks:
        np.testing.assert_allclose(H[:, start:start + 3], 0.0)


def test_heading_wraps_across_pi_without_large_innovation():
    geometry = _geometry()
    state = _state(geometry, heading=-math.pi + 0.01, imu_angle=(0.0, 0.0))
    measurement = _measurement(
        geometry, state, rows=("heading",),
        targets=(math.pi - 0.01,), variances=(1.0,)
    )
    si = StateIndex.from_config({})
    result = RoadConstraint(RoadConfig()).build(
        _estimator(state, si, P=np.eye(si.dim) * 100.0), measurement
    )

    assert result.measurement is not None
    Z, H, R = result.measurement
    assert abs(float(Z[0])) == pytest.approx(0.02, abs=1e-10)
    assert H.shape == (1, 15)
    assert R[0, 0] == pytest.approx(1.0)


def test_boundary_dead_zone_removes_only_lateral_row():
    geometry = _geometry()
    state = _state(geometry, lateral_offset=2.0, imu_angle=(0.0, 0.0))
    measurement = _measurement(geometry, state, half_width=5.0,
                               targets=(5.0, geometry[-1]))
    si = StateIndex.from_config({})
    result = RoadConstraint(RoadConfig()).build(
        _estimator(state, si, P=np.eye(si.dim) * 10.0), measurement
    )

    assert result.measurement is not None
    Z, H, R = result.measurement
    assert result.row_labels == ("heading",)
    assert Z.shape == (1,)
    assert H.shape == (1, 15)
    assert R.shape == (1, 1)
    assert any("lateral:inside" in reason for reason in result.reasons)


def test_degenerate_heading_keeps_valid_lateral_row():
    geometry = _geometry()
    state = _state(geometry, lateral_offset=8.0, imu_angle=(0.0, 0.0))
    frame = geometry[0]
    C_b_u = np.column_stack(([0.0, 0.0, 1.0], [1.0, 0.0, 0.0],
                             [0.0, 1.0, 0.0]))
    state.C_b_e = frame.ecef_to_enu.T @ C_b_u
    measurement = _measurement(geometry, state, half_width=5.0,
                               targets=(5.0, geometry[-1]))
    si = StateIndex.from_config({})
    result = RoadConstraint(RoadConfig()).build(
        _estimator(state, si, P=np.eye(si.dim) * 10.0), measurement
    )

    assert result.measurement is not None
    Z, H, R = result.measurement
    assert result.row_labels == ("lateral",)
    assert Z[0] == pytest.approx(3.0, abs=1e-8)
    assert H.shape == (1, 15)
    assert R.shape == (1, 1)
    assert any("heading:degenerate" in reason for reason in result.reasons)


def test_single_row_nis_rejection_does_not_discard_heading():
    geometry = _geometry()
    state = _state(geometry, imu_angle=(0.0, 0.0))
    si = StateIndex.from_config({})
    x = np.zeros(si.dim)
    x[si.pos:si.pos + 3] = geometry[0].ecef_to_enu.T @ np.array([
        geometry[4][0] * 100.0, geometry[4][1] * 100.0, 0.0,
    ])
    measurement = _measurement(geometry, state, half_width=5.0,
                               variances=(4.0, math.radians(3.0) ** 2))
    result = RoadConstraint(RoadConfig()).build(
        _estimator(state, si, P=np.eye(si.dim) * 1e-9, x=x), measurement
    )

    assert result.measurement is not None
    assert result.row_labels == ("heading",)
    assert any("lateral:nis" in reason for reason in result.reasons)


def test_joint_nis_rejects_two_individually_plausible_rows():
    geometry = _geometry()
    state = _state(geometry, lateral_offset=2.2,
                   heading=geometry[-1] + 2.2,
                   imu_angle=(0.0, 0.0))
    measurement = _measurement(
        geometry, state, mode="centerline", half_width=5.0,
        targets=(0.0, geometry[-1]), variances=(1.0, 1.0)
    )
    si = StateIndex.from_config({})
    result = RoadConstraint(RoadConfig()).build(
        _estimator(state, si, P=np.eye(si.dim) * 1e-9), measurement
    )

    assert result.measurement is None
    assert result.row_labels == ()
    assert result.nis is not None and result.nis > 9.21
    assert any("joint_nis" in reason for reason in result.reasons)


@pytest.mark.parametrize("si", [
    StateIndex.from_config({}),
    TcStateIndex.from_config({}, "spp"),
])
def test_h_uses_runtime_state_dimension_and_zeroes_tc_tail(si):
    geometry = _geometry()
    state = _state(geometry, imu_angle=(0.0, 0.0))
    measurement = _measurement(geometry, state, half_width=5.0)
    result = RoadConstraint(RoadConfig(nis_gate_1d=1e9, nis_gate_2d=1e9)).build(
        _estimator(state, si, P=np.eye(si.dim) * 10.0), measurement
    )

    assert result.measurement is not None
    _Z, H, _R = result.measurement
    assert H.shape == (2, si.dim)
    if si.dim > 15:
        np.testing.assert_allclose(H[:, 15:], 0.0)
