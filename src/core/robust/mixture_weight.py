"""Gaussian–Laplace mixture weights for the iterative EKF methods 6/7."""

import math

import numpy as np

from src.core.robust.weight_function import IGG3Weight


class MixtureWeight:
    """Estimate row variance factors while freezing each group's first scale.

    The Gaussian component uses a MAD scale estimated once per update attempt;
    EM updates only the mixture probability and Laplace scale.  MAD–GLM stores
    an initial robust rejection mask and retains it throughout the outer EKF
    iterations.

    Group-level noise inflation (``max_sigma_scale``) was removed on
    2026-10-15: a single bad observation must not scale the whole group, so the
    mixture provides per-row factors only.  Fixed nominal calibration stays in
    ``RobustEstimator.calibrate_nominal_R``.
    """

    def __init__(self, method: str, *, min_samples=6, mad_min_samples=4,
                 em_max_iterations=10, em_tolerance=1.0e-3,
                 alpha_init=0.4, alpha_min=0.05, alpha_max=0.95,
                 max_row_inflation=1.0e4,
                 mad_k=3.0, reject_factor=IGG3Weight.REJECT_FACTOR,
                 stage2_grouping="observation",
                 group_inflation_cap=0.0, glm_center="zero"):
        """作用：初始化对象并保存后续处理所需的参数。

参数说明：
    method (str): str 类型的 method 输入，供本函数执行对应处理。
    min_samples: 调用方传入的 min_samples 数据，供当前处理流程使用。
    mad_min_samples: 调用方传入的 mad_min_samples 数据，供当前处理流程使用。
    em_max_iterations: 调用方传入的 em_max_iterations 数据，供当前处理流程使用。
    em_tolerance: 调用方传入的 em_tolerance 数据，供当前处理流程使用。
    alpha_init: 调用方传入的 alpha_init 数据，供当前处理流程使用。
    alpha_min: 调用方传入的 alpha_min 数据，供当前处理流程使用。
    alpha_max: 调用方传入的 alpha_max 数据，供当前处理流程使用。
    max_row_inflation: 调用方传入的 max_row_inflation 数据，供当前处理流程使用。
    mad_k: 调用方传入的 mad_k 数据，供当前处理流程使用。
    reject_factor: 调用方传入的 reject_factor 数据，供当前处理流程使用。
    stage2_grouping: 调用方传入的 stage2_grouping 数据，供当前处理流程使用。
    group_inflation_cap: 调用方传入的 group_inflation_cap 数据，供当前处理流程使用。
    glm_center: 调用方传入的 glm_center 数据，供当前处理流程使用。

输出说明：
    无返回值；函数执行结果为 None。"""
        if method not in {"glm", "madr_glm"}:
            raise ValueError(f"unsupported mixture method: {method}")
        if stage2_grouping not in {"observation", "compatible_pool",
                                   "system_type"}:
            raise ValueError(
                "stage2_grouping must be 'observation', 'compatible_pool' or"
                " 'system_type'")
        if (stage2_grouping in {"compatible_pool", "system_type"}
                and method != "madr_glm"):
            raise ValueError(
                f"{stage2_grouping} stage2_grouping requires madr_glm")
        if not np.all(np.isfinite([
                em_tolerance, alpha_init, alpha_min, alpha_max,
                max_row_inflation, mad_k, reject_factor,
                group_inflation_cap])):
            raise ValueError("GLM parameters must be finite")
        if min_samples < 1 or mad_min_samples < 1 or em_max_iterations < 1:
            raise ValueError("GLM sample and iteration limits must be positive")
        if em_tolerance <= 0 or not 0 < alpha_min <= alpha_init <= alpha_max < 1:
            raise ValueError("invalid GLM EM tolerance or alpha bounds")
        if max_row_inflation < 1 or mad_k <= 0 or reject_factor < 1:
            raise ValueError("invalid GLM inflation or MAD threshold")
        if group_inflation_cap < 0:
            raise ValueError("group_inflation_cap must be >= 0 (0 disables)")
        if glm_center not in {"zero", "frozen_median"}:
            raise ValueError(
                "glm_center must be 'zero' or 'frozen_median'")
        self.method = method
        self.min_samples = int(min_samples)
        self.mad_min_samples = int(mad_min_samples)
        self.em_max_iterations = int(em_max_iterations)
        self.em_tolerance = float(em_tolerance)
        self.alpha_init = float(alpha_init)
        self.alpha_min = float(alpha_min)
        self.alpha_max = float(alpha_max)
        self.max_row_inflation = float(max_row_inflation)
        self.mad_k = float(mad_k)
        self.reject_factor = float(reject_factor)
        self.stage2_grouping = stage2_grouping
        self.group_inflation_cap = float(group_inflation_cap)
        self.glm_center = str(glm_center)

    def initial_mask(self, residual, iteration_state, group_key):
        """作用：Return the first MAD mask for one original semantic observation group.

参数说明：
    residual: 调用方传入的 residual 数据，供当前处理流程使用。
    iteration_state: 调用方传入的 iteration_state 数据，供当前处理流程使用。
    group_key: 调用方传入的 group_key 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        values = np.asarray(residual, dtype=np.float64).reshape(-1)
        if not values.size:
            return np.ones(0, dtype=bool)
        if not np.all(np.isfinite(values)):
            raise ValueError("MAD group residuals must be finite")
        entry = iteration_state.groups.get(group_key)
        if entry is None:
            median = float(np.median(values))
            mad = float(np.median(np.abs(values - median)))
            sigma = max(1.4826 * mad, np.finfo(float).eps)
            keep = np.ones(values.size, dtype=bool)
            phase_or_doppler = bool(group_key and group_key[0] in {
                "phase", "doppler"})
            if not phase_or_doppler and values.size >= self.mad_min_samples:
                z0 = np.abs(values - median) / sigma
                keep = z0 <= self.mad_k
            entry = {
                "center": median,
                "sigma": sigma,
                "nominal_sigma": 1.0,
                "keep": keep,
            }
            iteration_state.groups[group_key] = entry
        keep = np.asarray(entry["keep"], dtype=bool)
        if keep.shape != values.shape:
            raise ValueError("GLM iteration group changed rows; rebuild the context")
        return keep.copy()

    def compute_compatible_pool(self, residual, nominal_variances, stage1_keep,
                                iteration_state, group_key):
        """作用：Apply Stage 2 to a compatible pool using fixed Stage 1 decisions.

参数说明：
    residual: 调用方传入的 residual 数据，供当前处理流程使用。
    nominal_variances: 调用方传入的 nominal_variances 数据，供当前处理流程使用。
    stage1_keep: 调用方传入的 stage1_keep 数据，供当前处理流程使用。
    iteration_state: 调用方传入的 iteration_state 数据，供当前处理流程使用。
    group_key: 调用方传入的 group_key 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        values = np.asarray(residual, dtype=np.float64).reshape(-1)
        variances = np.asarray(nominal_variances, dtype=np.float64).reshape(-1)
        keep = np.asarray(stage1_keep, dtype=bool).reshape(-1)
        if values.size != variances.size or values.size != keep.size or not values.size:
            raise ValueError("compatible GLM pool inputs must have matching nonempty rows")
        if (not np.all(np.isfinite(values)) or not np.all(np.isfinite(variances))
                or np.any(variances <= 0.0)):
            raise ValueError("compatible GLM pool values must be finite and positive")
        entry = iteration_state.groups.get(group_key)
        if entry is None:
            median = float(np.median(values))
            mad = float(np.median(np.abs(values - median)))
            sigma = max(1.4826 * mad, np.finfo(float).eps)
            entry = {
                "center": median,
                "sigma": sigma,
                "nominal_sigma": math.sqrt(float(np.median(variances))),
                "keep": keep.copy(),
            }
            iteration_state.groups[group_key] = entry
        elif not np.array_equal(np.asarray(entry["keep"], dtype=bool), keep):
            raise ValueError("compatible pool Stage 1 mask changed; rebuild the context")
        return self.compute_group(values, variances, iteration_state, group_key)

    def compute_group(self, residual, nominal_variances, iteration_state,
                      group_key, stage1_keep=None):
        """作用：Return per-row variance factors and the group status.

The group scale is no longer inflated from the residuals: the mixture
provides row factors in ``[1, max_row_inflation]`` only, so one bad
observation cannot downweight its whole group.  Nominal variance
calibration is handled before this call by the estimator.

参数说明：
    residual: 调用方传入的 residual 数据，供当前处理流程使用。
    nominal_variances: 调用方传入的 nominal_variances 数据，供当前处理流程使用。
    iteration_state: 调用方传入的 iteration_state 数据，供当前处理流程使用。
    group_key: 调用方传入的 group_key 数据，供当前处理流程使用。
    stage1_keep: 调用方传入的 stage1_keep 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        values = np.asarray(residual, dtype=np.float64).reshape(-1)
        variances = np.asarray(nominal_variances, dtype=np.float64).reshape(-1)
        factors = np.ones_like(values)
        if values.size != variances.size or not values.size:
            return factors, "insufficient_samples"
        if not np.all(np.isfinite(values)) or not np.all(np.isfinite(variances)) \
                or np.any(variances <= 0.0):
            return factors, "invalid_group"

        supplied_keep = (None if stage1_keep is None else
                         np.asarray(stage1_keep, dtype=bool).reshape(-1))
        if supplied_keep is not None and supplied_keep.shape != values.shape:
            raise ValueError("GLM Stage-1 mask does not match the observation group")
        entry = iteration_state.groups.get(group_key)
        if entry is None:
            median = float(np.median(values))
            mad = float(np.median(np.abs(values - median)))
            robust_sigma = 1.4826 * mad
            nominal_sigma = math.sqrt(float(np.median(variances)))
            sigma = max(robust_sigma, np.finfo(float).eps)
            keep = (supplied_keep.copy() if supplied_keep is not None
                    else np.ones(values.size, dtype=bool))
            phase_or_doppler = bool(group_key and group_key[0] in {
                "phase", "doppler"})
            if (supplied_keep is None and self.method == "madr_glm"
                    and not phase_or_doppler
                    and values.size >= self.mad_min_samples):
                z0 = np.abs(values - median) / max(
                    robust_sigma, np.finfo(float).eps)
                keep = z0 <= self.mad_k
            entry = {
                "center": median,
                "sigma": sigma,
                "nominal_sigma": nominal_sigma,
                "keep": keep,
            }
            iteration_state.groups[group_key] = entry

        keep = np.asarray(entry["keep"], dtype=bool)
        if keep.shape != values.shape:
            raise ValueError("GLM iteration group changed rows; rebuild the context")
        if supplied_keep is not None and not np.array_equal(keep, supplied_keep):
            raise ValueError("GLM Stage-1 mask changed; rebuild the context")
        if self.method == "madr_glm":
            factors[~keep] = self.reject_factor
        active = values[keep]
        if active.size < self.min_samples:
            return factors, "insufficient_samples"

        sigma = float(entry["sigma"])
        if sigma <= np.finfo(float).eps:
            # Preserve finite behavior for an exactly constant group.
            return factors, "degenerate_scale"
        # The C methods reinitialize EM per outer state iteration while
        # retaining the first MAD-derived Gaussian scale for this epoch.
        # ``frozen_median`` recentres the mixture on the group's first-stage
        # median so a systematic group offset is not misread as heavy tails.
        fit_values = active
        if self.glm_center == "frozen_median":
            fit_values = active - float(entry["center"])
        alpha = self.alpha_init
        b = max(sigma / math.sqrt(2.0), np.finfo(float).eps)
        log_norm = math.log(math.sqrt(2.0 * math.pi) * sigma)
        abs_active = np.abs(fit_values)
        for _ in range(self.em_max_iterations):
            log_g = (math.log(alpha) - log_norm
                     - 0.5 * np.square(fit_values / sigma))
            log_l = (math.log1p(-alpha) - math.log(2.0 * b)
                     - abs_active / b)
            difference = np.clip(log_l - log_g, -700.0, 700.0)
            responsibility = 1.0 / (1.0 + np.exp(difference))
            alpha_new = float(np.clip(
                np.mean(responsibility), self.alpha_min, self.alpha_max))
            laplace_mass = float(np.sum(1.0 - responsibility))
            if laplace_mass <= np.finfo(float).eps:
                b_new = b
            else:
                b_new = max(float(np.sum((1.0 - responsibility) * abs_active)
                                       / laplace_mass),
                            np.finfo(float).eps)
            change = max(
                abs(alpha_new - alpha) / max(alpha, np.finfo(float).eps),
                abs(b_new - b) / max(b, np.finfo(float).eps),
            )
            alpha, b = alpha_new, b_new
            if change <= self.em_tolerance:
                break

        sigma_eff = sigma
        if self.method == "madr_glm" and self.group_inflation_cap > 0.0:
            # C rekf_madrglm 2.3: dynamic group variance inflation from the
            # kept-row RMS relative to the nominal R diagonal, clamped to
            # [1, cap] (C default cap 3.0).  Applied to every kept row and
            # folded into the Gaussian density exactly as robustest.c does.
            nominal_sigma = max(float(entry["nominal_sigma"]),
                                np.finfo(float).eps)
            inflate = float(np.sqrt(np.mean(np.square(active)))) / nominal_sigma
            inflate = float(np.clip(inflate, 1.0, self.group_inflation_cap))
            sigma_eff = sigma * inflate
            group_scale = inflate * inflate
        else:
            group_scale = 1.0
        log_norm_eff = math.log(math.sqrt(2.0 * math.pi) * sigma_eff)
        log_g = (math.log(alpha) - log_norm_eff
                 - 0.5 * np.square(fit_values / sigma_eff))
        log_l = math.log1p(-alpha) - math.log(2.0 * b) - abs_active / b
        difference = np.clip(log_l - log_g, -700.0, 700.0)
        gaussian_probability = 1.0 / (1.0 + np.exp(difference))
        # Derivative of the Gaussian–Laplace mixture log density, converted
        # to a variance expansion factor as in robustest.c's IRLS step.
        normalized_weight = (gaussian_probability + (1.0 - gaussian_probability)
                             * (sigma_eff ** 2 / np.maximum(
                                 b * abs_active, np.finfo(float).eps)))
        row_factors = 1.0 / np.maximum(
            normalized_weight, 1.0 / self.max_row_inflation)
        # Row-only clamp: a Laplace weight above one must not fall below one.
        row_factors = np.clip(row_factors, 1.0, self.max_row_inflation)
        factors[keep] = row_factors * group_scale
        factors[~keep] = self.reject_factor
        return factors, "adjusted"
