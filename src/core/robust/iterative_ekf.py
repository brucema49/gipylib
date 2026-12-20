"""Shared outer EKF iteration for the iterative R-only methods 6 and 7."""

from dataclasses import dataclass

import numpy as np

from src.core.robust.types import IterationState


def _relative_state_change(candidate, previous, prior):
    """作用：Compare EKF corrections, independent of large coordinate origins.

参数说明：
    candidate: 调用方传入的 candidate 数据，供当前处理流程使用。
    previous: 调用方传入的 previous 数据，供当前处理流程使用。
    prior: 调用方传入的 prior 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    candidate_correction = candidate - prior
    previous_correction = previous - prior
    scale = np.maximum(
        1.0, np.maximum(np.abs(candidate_correction),
                        np.abs(previous_correction)))
    return float(np.max(np.abs(candidate - previous) / scale))


def _relative_factor_change(candidate, previous):
    """作用：Use row-wise scales so one extreme factor cannot mask other rows.

参数说明：
    candidate: 调用方传入的 candidate 数据，供当前处理流程使用。
    previous: 调用方传入的 previous 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    scale = np.maximum(1.0, np.maximum(np.abs(candidate), np.abs(previous)))
    return float(np.max(np.abs(candidate - previous) / scale))


@dataclass
class IterativeEKFResult:
    status: str
    usable: bool
    converged: bool
    iterations: int
    x: np.ndarray
    P: np.ndarray
    R: np.ndarray
    factors: np.ndarray
    method: str
    fallback_reason: str | None = None


class IterativeRobustEKF:
    """Recompute R and solve each candidate from one frozen x0/P0 snapshot."""

    def __init__(self, config: dict | None = None):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            config (dict | None): 运行配置字典，包含当前模块所需的选项。

        输出说明：
            无返回值；函数执行结果为 None。"""
        robust_cfg = (config or {}).get("robust", {}) or {}
        cfg = robust_cfg.get("iterative_ekf", {}) or {}
        self.max_iterations = int(cfg.get("max_iterations", 10))
        self.state_tolerance = float(cfg.get("state_tolerance", 1.0e-4))
        self.weight_tolerance = float(cfg.get("weight_tolerance", 1.0e-4))
        self.failure_policy = str(
            robust_cfg.get("failure_policy", "reject")).lower()
        if self.max_iterations < 1:
            raise ValueError("robust.iterative_ekf.max_iterations must be positive")
        if (not np.all(np.isfinite([self.state_tolerance, self.weight_tolerance]))
                or self.state_tolerance <= 0 or self.weight_tolerance <= 0):
            raise ValueError("iterative EKF tolerances must be positive")
        if self.failure_policy not in {"reject", "nominal"}:
            raise ValueError("robust.failure_policy must be 'reject' or 'nominal'")

    def solve(self, robust, *, x_prior, P_prior, innovation, H, R_nominal,
              observations=None, source="gnss", stage="tc", mode="",
              solve_once):
        """作用：处理solve并返回对应结果。

参数说明：
    robust: 用于稳健估计的估计器；可以为空以使用默认配置。
    x_prior: 调用方传入的 x_prior 数据，供当前处理流程使用。
    P_prior: 更新前的状态协方差矩阵。
    innovation: 调用方传入的 innovation 数据，供当前处理流程使用。
    H: 观测模型的设计矩阵。
    R_nominal: 调用方传入的 R_nominal 数据，供当前处理流程使用。
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    source: 用于标识当前观测或处理来源的名称。
    stage: 调用方传入的 stage 数据，供当前处理流程使用。
    mode: 调用方传入的 mode 数据，供当前处理流程使用。
    solve_once: 调用方传入的 solve_once 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if robust.method not in {"glm", "madr_glm"}:
            raise ValueError("IterativeRobustEKF supports robust methods 6 and 7")
        x0 = np.asarray(x_prior, dtype=np.float64).reshape(-1).copy()
        P0 = np.asarray(P_prior, dtype=np.float64).copy()
        v0 = np.asarray(innovation, dtype=np.float64).reshape(-1).copy()
        H0 = np.asarray(H, dtype=np.float64).copy()
        R0 = np.asarray(R_nominal, dtype=np.float64).copy()
        if (P0.shape != (x0.size, x0.size) or H0.shape != (v0.size, x0.size)
                or R0.shape != (v0.size, v0.size)):
            raise ValueError("iterative EKF input dimensions are inconsistent")
        if not all(np.all(np.isfinite(a)) for a in (x0, P0, v0, H0, R0)):
            raise ValueError("iterative EKF inputs must be finite")
        if not np.allclose(R0, R0.T, rtol=1e-10, atol=1e-12):
            raise ValueError("iterative EKF R must be symmetric positive definite")
        try:
            np.linalg.cholesky(R0)
        except np.linalg.LinAlgError as exc:
            raise ValueError("iterative EKF R must be positive definite") from exc

        local_state = IterationState()
        residual = v0.copy()
        previous_x = None
        previous_factors = None
        last = None
        for iteration in range(1, self.max_iterations + 1):
            try:
                adjustment = robust.adjust_R(
                    v0, H0, R0, P0, source=source,
                    observations=observations,
                    context={"stage": stage, "mode": mode},
                    weight_residual=residual, iteration_state=local_state,
                    return_info=True,
                )
            except (ArithmeticError, FloatingPointError,
                    np.linalg.LinAlgError, TypeError, ValueError) as exc:
                return self._fallback(
                    solve_once, robust, x0, P0, v0, H0, R0,
                    np.ones(v0.size), iteration - 1,
                    f"adjustment_error:{exc}", observations=observations,
                    source=source, iteration_state=local_state,
                    stage=stage, mode=mode)
            if not adjustment.usable:
                return self._fallback(
                    solve_once, robust, x0, P0, v0, H0, R0,
                    adjustment.factors, iteration - 1,
                    adjustment.reason or "adjustment_unusable",
                    observations=observations, source=source,
                    iteration_state=local_state, stage=stage, mode=mode)
            try:
                solved = solve_once(
                    x0.copy(), P0.copy(), v0.copy(), H0.copy(),
                    adjustment.R.copy())
                if len(solved) == 2:
                    x_candidate, P_candidate = solved
                    R_candidate = adjustment.R
                else:
                    x_candidate, P_candidate, R_candidate = solved
                x_candidate = np.asarray(x_candidate, dtype=np.float64).reshape(-1)
                P_candidate = np.asarray(P_candidate, dtype=np.float64)
                R_candidate = np.asarray(R_candidate, dtype=np.float64)
            except (ArithmeticError, FloatingPointError, np.linalg.LinAlgError,
                    TypeError, ValueError) as exc:
                return self._fallback(
                    solve_once, robust, x0, P0, v0, H0, R0,
                    adjustment.factors, iteration, f"solve_error:{exc}",
                    observations=observations, source=source,
                    iteration_state=local_state, stage=stage, mode=mode)
            if (x_candidate.shape != x0.shape
                    or P_candidate.shape != P0.shape
                    or R_candidate.shape != R0.shape
                    or not np.all(np.isfinite(x_candidate))
                    or not np.all(np.isfinite(P_candidate))
                    or not np.all(np.isfinite(R_candidate))):
                return self._fallback(
                    solve_once, robust, x0, P0, v0, H0, R0,
                    adjustment.factors, iteration, "invalid_candidate",
                    observations=observations, source=source,
                    iteration_state=local_state, stage=stage, mode=mode)

            last = (x_candidate, 0.5 * (P_candidate + P_candidate.T),
                    adjustment, R_candidate)
            local_state.iteration = iteration
            if previous_x is not None:
                state_delta = _relative_state_change(
                    x_candidate, previous_x, x0)
                weight_delta = _relative_factor_change(
                    adjustment.factors, previous_factors)
                if (state_delta <= self.state_tolerance
                        and weight_delta <= self.weight_tolerance):
                    return IterativeEKFResult(
                        "accepted", True, True, iteration,
                        x_candidate.copy(), last[1].copy(), R_candidate.copy(),
                        adjustment.factors.copy(), robust.method)
            previous_x = x_candidate.copy()
            previous_factors = adjustment.factors.copy()
            # v0 remains the measurement update innovation; this residual is
            # used only to refresh the next R estimate.
            residual = v0 - H0 @ (x_candidate - x0)

        return self._fallback(
            solve_once, robust, x0, P0, v0, H0, R0,
            last[2].factors if last else np.ones(v0.size),
            self.max_iterations, "max_iterations", observations=observations,
            source=source, iteration_state=local_state, stage=stage, mode=mode)

    def _fallback(self, solve_once, robust, x0, P0, v0, H0, R0,
                  factors, iterations, reason, observations=None, source="gnss",
                  iteration_state=None, stage="tc", mode=""):
        """作用：处理fallback并返回对应结果。

参数说明：
    solve_once: 调用方传入的 solve_once 数据，供当前处理流程使用。
    robust: 用于稳健估计的估计器；可以为空以使用默认配置。
    x0: 调用方传入的 x0 数据，供当前处理流程使用。
    P0: 调用方传入的 P0 数据，供当前处理流程使用。
    v0: 调用方传入的 v0 数据，供当前处理流程使用。
    H0: 调用方传入的 H0 数据，供当前处理流程使用。
    R0: 调用方传入的 R0 数据，供当前处理流程使用。
    factors: 调用方传入的 factors 数据，供当前处理流程使用。
    iterations: 调用方传入的 iterations 数据，供当前处理流程使用。
    reason: 调用方传入的 reason 数据，供当前处理流程使用。
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    source: 用于标识当前观测或处理来源的名称。
    iteration_state: 调用方传入的 iteration_state 数据，供当前处理流程使用。
    stage: 调用方传入的 stage 数据，供当前处理流程使用。
    mode: 调用方传入的 mode 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if robust.method == "madr_glm" \
                and reason != "all_observations_rejected":
            try:
                fallback_method = (
                    "madr_pool" if robust.stage2_grouping == "compatible_pool"
                    else "madr")
                adjustment = robust.adjust_R(
                    v0, H0, R0, P0, source=source, observations=observations,
                    context={"stage": stage, "mode": mode},
                    fallback_method=fallback_method,
                    iteration_state=iteration_state, return_info=True)
                if not adjustment.usable:
                    return IterativeEKFResult(
                        "rejected", False, False, iterations, x0.copy(),
                        P0.copy(), R0.copy(), adjustment.factors.copy(),
                        robust.method, "all_observations_rejected")
                mad_R = adjustment.R
                mad_factors = adjustment.factors
                solved = solve_once(
                    x0.copy(), P0.copy(), v0.copy(), H0.copy(), mad_R.copy())
                x_mad, P_mad = solved[:2]
                R_mad = solved[2] if len(solved) > 2 else mad_R
                x_mad = np.asarray(x_mad, dtype=np.float64).reshape(-1)
                P_mad = np.asarray(P_mad, dtype=np.float64)
                R_mad = np.asarray(R_mad, dtype=np.float64)
                if (x_mad.shape == x0.shape and P_mad.shape == P0.shape
                        and R_mad.shape == R0.shape
                        and np.all(np.isfinite(x_mad))
                        and np.all(np.isfinite(P_mad))
                        and np.all(np.isfinite(R_mad))):
                    return IterativeEKFResult(
                        "fallback", True, False, iterations, x_mad.copy(),
                        0.5 * (P_mad + P_mad.T), R_mad.copy(),
                        mad_factors.copy(), robust.method,
                        f"{reason};mad_only")
            except (ArithmeticError, FloatingPointError,
                    np.linalg.LinAlgError, TypeError, ValueError):
                reason = f"{reason};mad_only_failed"
        if self.failure_policy == "nominal" \
                and reason != "all_observations_rejected":
            try:
                R_calibrated, _nominal_factors = robust.calibrate_nominal_R(
                    R0, source, observations=observations,
                    context={"stage": stage, "mode": mode})
                solved = solve_once(x0.copy(), P0.copy(), v0.copy(),
                                    H0.copy(), R_calibrated.copy())
                x, P = solved[:2]
                R_effective = solved[2] if len(solved) > 2 else R_calibrated
                x = np.asarray(x, dtype=np.float64).reshape(-1)
                P = np.asarray(P, dtype=np.float64)
                R_effective = np.asarray(R_effective, dtype=np.float64)
                if (x.shape == x0.shape and P.shape == P0.shape
                        and R_effective.shape == R0.shape
                        and np.all(np.isfinite(x))
                        and np.all(np.isfinite(P))
                        and np.all(np.isfinite(R_effective))):
                    return IterativeEKFResult(
                        "fallback", True, False, iterations, x.copy(),
                        0.5 * (P + P.T), R_effective.copy(),
                        np.ones(v0.size), robust.method, reason)
            except (ArithmeticError, FloatingPointError,
                    np.linalg.LinAlgError, ValueError):
                reason = f"{reason};nominal_fallback_failed"
        return IterativeEKFResult(
            "rejected", False, False, iterations, x0.copy(), P0.copy(),
            R0.copy(), np.asarray(factors, dtype=np.float64).copy(),
            robust.method, reason)
