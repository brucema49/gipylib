"""R-only robust weighting shared by GNSS and motion measurement updates."""

import logging
import copy
from dataclasses import is_dataclass, replace

import numpy as np

from src.core.robust.mixture_weight import MixtureWeight
from src.core.robust.iterative_ekf import IterativeRobustEKF
from src.core.robust.innovation_monitor import InnovationMonitor
from src.core.robust.types import AdjustmentResult, IterationState
from src.core.robust.weight_function import (
    HuberWeight,
    IGG3Weight,
    MadRejectWeight,
    MedianWeight,
    QuartileIGG3Weight,
)

logger = logging.getLogger(__name__)

_DEFAULT_SOURCES = ("gnss", "nhc", "zupt", "zaru")
_METHOD_NAMES = {
    0: "none",
    1: "igg3_quartile",
    2: "igg3_classic",
    3: "huber",
    4: "median",
    5: "madr",
    6: "glm",
    7: "madr_glm",
}
_METHOD_ALIASES = {
    "none": "none",
    "igg3_quartile": "igg3_quartile",
    "quartile_igg3": "igg3_quartile",
    "igg3_classic": "igg3_classic",
    "igg3": "igg3_classic",
    "huber": "huber",
    "median": "median",
    "madr": "madr",
    "mad_reject": "madr",
    "glm": "glm",
    "madr_glm": "madr_glm",
}


def _normalise_method(value):
    """作用：规范化method相关数据。

参数说明：
    value: 调用方传入的 value 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if isinstance(value, (int, np.integer)):
        if int(value) not in _METHOD_NAMES:
            raise ValueError(f"unknown robust method number: {value!r}")
        return _METHOD_NAMES[int(value)]
    key = str(value).strip().lower()
    if key.isdigit():
        number = int(key)
        if number not in _METHOD_NAMES:
            raise ValueError(f"unknown robust method number: {value!r}")
        return _METHOD_NAMES[number]
    if key in _METHOD_ALIASES:
        return _METHOD_ALIASES[key]
    if key == "imorkf":
        raise ValueError("imorkf is unsupported; project method 3 is huber")
    raise ValueError(f"unknown robust method: {value!r}")


def _metadata_value(row, name, default=None):
    """作用：处理metadata value并返回对应结果。

参数说明：
    row: 调用方传入的 row 数据，供当前处理流程使用。
    name: 用于标识工作线程的名称。
    default: 调用方传入的 default 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if isinstance(row, dict):
        return row.get(name, default)
    return getattr(row, name, default)


def _is_constraint(row):
    """作用：判断是否为constraint条件是否成立。

参数说明：
    row: 调用方传入的 row 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    return (bool(_metadata_value(row, "is_constraint", False))
            or str(_metadata_value(row, "kind", "")).endswith("constraint"))


def _group_observations(observations, count):
    """作用：分组observations相关数据。

参数说明：
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    count: 调用方传入的 count 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if observations is None:
        return [("all", np.arange(count))]
    rows = list(observations)
    if len(rows) != count:
        raise ValueError("adjust_R: observations metadata length does not match v")
    groups = {}
    for index, row in enumerate(rows):
        if _is_constraint(row):
            continue
        key = tuple(_metadata_value(row, name, "") for name in (
            "kind", "system", "frequency", "ref_sat", "unit"))
        explicit = _metadata_value(row, "group_id")
        if explicit is not None:
            key += ("group", explicit)
        groups.setdefault(key, []).append(index)
    return [(key, np.asarray(indices, dtype=int))
            for key, indices in groups.items()]


def _compatible_pool_observations(observations, count):
    """作用：Group physical rows that share kind, frequency, and unit.

参数说明：
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    count: 调用方传入的 count 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if observations is None:
        return [(('all', 'compatible_pool'), np.arange(count))]
    rows = list(observations)
    if len(rows) != count:
        raise ValueError("adjust_R: observations metadata length does not match v")
    groups = {}
    for index, row in enumerate(rows):
        if _is_constraint(row):
            continue
        key = tuple(_metadata_value(row, name, "") for name in (
            "kind", "frequency", "unit"))
        explicit = _metadata_value(row, "group_id")
        if explicit is not None:
            key += ("group", explicit)
        key = (key[0], "compatible_pool") + key[1:]
        groups.setdefault(key, []).append(index)
    return [(key, np.asarray(indices, dtype=int))
            for key, indices in groups.items()]


_SYSTEM_TYPE_POOLS = {
    # "G"/"E" are the compact trace names used by TC double differences.
    "gps_gal": frozenset({"g", "gps", "gal", "galileo", "e"}),
    "bds": frozenset({"c", "bds", "compass"}),
    "glo": frozenset({"r", "glo", "glonass"}),
}


def _system_type_class(system):
    """作用：Map one constellation to its system-type pool name.

参数说明：
    system: 调用方传入的 system 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    key = str(system if system is not None else "").strip().lower()
    for pool, members in _SYSTEM_TYPE_POOLS.items():
        if key in members:
            return pool
    return str(system if system is not None else "").strip().upper() or "unknown"


def _system_type_observations(observations, count):
    """作用：Group physical rows by observation kind and constellation pool only.

Codes form one class and phases form one class inside each pool; GPS and
Galileo share one pool while BDS and GLONASS stay separate. Frequency,
reference satellite, and unit no longer split a group, so small
single-frequency groups still reach ``min_samples`` for the GLM stage.

参数说明：
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    count: 调用方传入的 count 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if observations is None:
        return [(("all", "system_type", "all"), np.arange(count))]
    rows = list(observations)
    if len(rows) != count:
        raise ValueError("adjust_R: observations metadata length does not match v")
    groups = {}
    for index, row in enumerate(rows):
        if _is_constraint(row):
            continue
        key = (_metadata_value(row, "kind", ""), "system_type",
               _system_type_class(_metadata_value(row, "system", "")))
        explicit = _metadata_value(row, "group_id")
        if explicit is not None:
            key += ("group", explicit)
        groups.setdefault(key, []).append(index)
    return [(key, np.asarray(indices, dtype=int))
            for key, indices in groups.items()]


_MAD_SYSTEM_ALIASES = {
    "g": "GPS", "gps": "GPS",
    "e": "GAL", "gal": "GAL", "galileo": "GAL",
    "c": "BDS", "bds": "BDS", "cmp": "BDS", "compass": "BDS",
    "r": "GLO", "glo": "GLO", "glonass": "GLO",
    "j": "QZS", "q": "QZS", "qzs": "QZS", "qzss": "QZS",
    "i": "IRN", "irn": "IRN", "navic": "IRN",
    "s": "SBS", "sbs": "SBS", "sbas": "SBS",
}
_MAD_SCALE_EPSILON = 1.0e-15


def _system_mad_observations(observations, count):
    """作用：Return code rows grouped by constellation, independent of signal details.

参数说明：
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    count: 调用方传入的 count 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if observations is None:
        return [(('system_mad', 'all'), np.arange(count, dtype=int))]
    rows = list(observations)
    if len(rows) != count:
        raise ValueError("adjust_R: observations metadata length does not match v")
    groups = {}
    for index, row in enumerate(rows):
        if _is_constraint(row):
            continue
        kind = str(_metadata_value(row, "kind", "")).strip().lower()
        if kind not in {"", "code", "pseudo", "pseudorange", "pr"}:
            continue
        system = str(_metadata_value(row, "system", "") or "").strip()
        canonical = _MAD_SYSTEM_ALIASES.get(system.lower(), system.upper() or "UNKNOWN")
        groups.setdefault(("system_mad", canonical), []).append(index)
    return [(key, np.asarray(indices, dtype=int))
            for key, indices in groups.items()]


def _adaptive_pool_code_observations(observations, *, threshold,
                                     stage2_grouping):
    """Use one code-only grouping view when any active code group is small.

    The input rows and their physical identity remain caller-owned. This
    view is shared by MAD, GLM, and the method-7 MAD-only fallback.
    """
    if observations is None or threshold == 0:
        return observations
    code_indices = [i for i, row in enumerate(observations)
                    if _metadata_value(row, "kind") == "code"
                    and _metadata_value(row, "unit") == "m"
                    and not _is_constraint(row)]
    if not code_indices:
        return observations
    code_rows = [observations[i] for i in code_indices]
    glm_grouping = {
        "observation": _group_observations,
        "system_type": _system_type_observations,
        "compatible_pool": _compatible_pool_observations,
    }[stage2_grouping]
    groups = (_system_mad_observations(code_rows, len(code_rows))
              + glm_grouping(code_rows, len(code_rows)))
    if not any(indices.size < threshold for _, indices in groups):
        return observations
    view = list(observations)
    labels = dict(system="ALL_CODE", frequency="ALL", ref_sat="ALL",
                  group_id=None)
    for i in code_indices:
        row = observations[i]
        if isinstance(row, dict):
            view[i] = dict(row, **labels)
        elif is_dataclass(row):
            view[i] = replace(row, **labels)
        else:
            view[i] = copy.copy(row)
            for name, value in labels.items():
                setattr(view[i], name, value)
    return view


def _mad_location_scale(values):
    """作用：处理mad location scale并返回对应结果。

参数说明：
    values: 待处理的数值序列。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    median = float(np.median(values))
    sigma = 1.4826 * float(np.median(np.abs(values - median)))
    return median, sigma


def _system_mad_mask(values, observations, *, k, min_samples,
                     iteration_state=None):
    """作用：Apply C-style Stage-1 MAD masks by system, with C's global fallback.

Per-system statistics use code rows only. C initializes a global median/MAD
from the full innovation vector and uses it when a system has too few code
rows or a degenerate MAD, so that fallback deliberately includes every row.

参数说明：
    values: 待处理的数值序列。
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    k: 调用方传入的 k 数据，供当前处理流程使用。
    min_samples: 调用方传入的 min_samples 数据，供当前处理流程使用。
    iteration_state: 调用方传入的 iteration_state 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    values = np.asarray(values, dtype=np.float64).reshape(-1)
    keep = np.ones(values.size, dtype=bool)
    groups = _system_mad_observations(observations, values.size)
    if values.size < min_samples:
        return keep, {key: "insufficient_samples" for key, _ in groups}, {}

    global_key = ("system_mad", "global")
    global_entry = (iteration_state.groups.get(global_key)
                    if iteration_state is not None else None)
    if global_entry is None:
        median, sigma = _mad_location_scale(values)
        global_entry = {
            "row_count": int(values.size), "median": median,
            "sigma": sigma, "valid": sigma >= _MAD_SCALE_EPSILON,
        }
        if iteration_state is not None:
            iteration_state.groups[global_key] = global_entry
    elif global_entry["row_count"] != values.size:
        raise ValueError("MAD iteration observation count changed; rebuild the context")

    global_valid = bool(global_entry["valid"])
    statuses = {}
    details = {}
    if not global_valid:
        status = ("degenerate_scale" if values.size >= min_samples
                  else "insufficient_samples")
        return keep, {key: status for key, _ in groups}, details

    for key, indices in groups:
        cache_key = ("system_mad_mask", key)
        entry = (iteration_state.groups.get(cache_key)
                 if iteration_state is not None else None)
        if entry is None:
            use_system = False
            if indices.size >= min_samples:
                center, sigma = _mad_location_scale(values[indices])
                use_system = sigma >= _MAD_SCALE_EPSILON
            if use_system:
                mode = "system"
                group_size = int(indices.size)
            else:
                center = float(global_entry["median"])
                sigma = float(global_entry["sigma"])
                mode = "global"
                group_size = int(values.size)
            local_keep = np.abs(values[indices] - center) / sigma <= k
            entry = {
                "indices": indices.copy(), "keep": local_keep.copy(),
                "median": center, "sigma": sigma, "mode": mode,
                "group_size": group_size,
            }
            if iteration_state is not None:
                iteration_state.groups[cache_key] = entry
        elif not np.array_equal(entry["indices"], indices):
            raise ValueError("MAD iteration system rows changed; rebuild the context")
        local_keep = np.asarray(entry["keep"], dtype=bool)
        if local_keep.shape != indices.shape:
            raise ValueError("MAD iteration system mask changed; rebuild the context")
        keep[indices] = local_keep
        statuses[key] = ("ready" if entry["mode"] == "system"
                         else "global_fallback")
        for row_index, is_kept in zip(indices, local_keep):
            details[int(row_index)] = {
                "group_size": int(entry["group_size"]),
                "median_m": float(entry["median"]),
                "mad_sigma_m": float(entry["sigma"]),
                "mad_z": float(abs(values[row_index] - entry["median"])
                                / entry["sigma"]),
                "rejected": not bool(is_kept),
                "scale_source": entry["mode"],
            }
    return keep, statuses, details


class RobustEstimator:
    """Choose a scalar R-inflation rule and preserve the full R covariance.

    The five positional arguments of :meth:`adjust_R` are backward compatible.
    Methods 0–5 produce a single R adjustment. Methods 6/7 provide the
    per-iteration R adjustment consumed by ``IterativeRobustEKF``.
    """

    def __init__(self, config: dict, stage: str | None = None):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            config (dict): 运行配置字典，包含当前模块所需的选项。
            stage (str | None): str | None 类型的 stage 输入，供本函数执行对应处理。

        输出说明：
            无返回值；函数执行结果为 None。"""
        root_cfg = dict((config or {}).get("robust", {}) or {})
        self.enabled = bool(root_cfg.get("enabled", False))
        self.stage = stage
        cfg = dict(root_cfg)
        if stage is not None:
            stage_method = (root_cfg.get("stage_defaults", {}) or {}).get(stage)
            if stage in {"initialization", "motion"} and stage_method is None:
                configured_method = str(root_cfg.get("method", "")).lower()
                if configured_method in {"6", "7", "glm", "madr_glm"}:
                    # Iterative GNSS EKF methods do not apply to WLS SPP seeds
                    # or per-IMU motion constraints.
                    stage_method = "none"
            if stage_method is not None:
                cfg["method"] = stage_method
        self.method = _normalise_method(
            cfg.get("method", cfg.get("method_id", "igg3_classic")))
        method_parameters = ((root_cfg.get("parameters", {}) or {}).get(
            self.method, {}) or {})
        if "max_sigma_scale" in method_parameters or "max_sigma_scale" in root_cfg:
            raise ValueError(
                "robust max_sigma_scale was removed on 2026-10-15; group-level"
                " noise inflation is no longer supported. Use per-row"
                " max_row_inflation and nominal_sigma_scale only")
        cfg.update(method_parameters)
        threshold = cfg.get("adaptive_pool_threshold", 5)
        if (isinstance(threshold, (bool, np.bool_))
                or not isinstance(threshold, (int, np.integer))
                or threshold < 0):
            raise ValueError("robust adaptive_pool_threshold must be a nonnegative integer")
        self.adaptive_pool_threshold = int(threshold)
        self.stage2_grouping = str(cfg.get("stage2_grouping", "observation"))
        if self.stage2_grouping not in {"observation", "compatible_pool",
                                        "system_type"}:
            raise ValueError(
                "robust stage2_grouping must be 'observation', 'compatible_pool'"
                " or 'system_type'")
        if (self.stage2_grouping in {"compatible_pool", "system_type"}
                and self.method != "madr_glm"):
            raise ValueError(
                f"{self.stage2_grouping} stage2_grouping requires madr_glm")
        sources = cfg.get("sources", list(_DEFAULT_SOURCES))
        self.sources = set(str(source) for source in sources)
        self.nominal_sigma_scale = float(root_cfg.get("nominal_sigma_scale", 1.0))
        max_sigma_scale = float(np.sqrt(np.finfo(np.float64).max))
        if (not np.isfinite(self.nominal_sigma_scale)
                or self.nominal_sigma_scale < 1.0
                or self.nominal_sigma_scale > max_sigma_scale):
            raise ValueError("robust.nominal_sigma_scale must be finite, >= 1, and squareable")
        self.log_adjustments = bool(cfg.get("log_adjustments", False))
        self.max_inflation = float(cfg.get("max_inflation", 1.0e6))
        self.reject_factor = float(cfg.get("reject_factor", 1.0e6))
        if not np.isfinite(self.max_inflation) or self.max_inflation < 1.0:
            raise ValueError("robust.max_inflation must be finite and >= 1")
        if not np.isfinite(self.reject_factor) or self.reject_factor < 1.0:
            raise ValueError("robust.reject_factor must be finite and >= 1")
        # Protective total-factor cap for methods 6/7 (issue 10-15 GLM plan
        # P2.1): limits the effective R amplification of kept rows.  0 or
        # None disables the cap.  This is NOT the removed group-scale
        # ``max_sigma_scale``; it bounds the final per-row factor.
        max_r_inflation = cfg.get("max_r_inflation", 0.0) or 0.0
        self.max_r_inflation = float(max_r_inflation)
        if self.max_r_inflation != 0.0 and (
                not np.isfinite(self.max_r_inflation)
                or self.max_r_inflation < 1.0):
            raise ValueError(
                "robust max_r_inflation must be 0 (disabled) or finite and >= 1")
        # Trigger threshold (P2.2): kept rows whose prior standardized
        # innovation |v|/sqrt(S_ii) is at or below this value keep factor 1.
        # 0 disables the trigger.
        self.downweight_trigger = float(cfg.get("downweight_trigger", 0.0)
                                        or 0.0)
        if (not np.isfinite(self.downweight_trigger)
                or self.downweight_trigger < 0.0):
            raise ValueError(
                "robust downweight_trigger must be finite and >= 0 (0 disables)")

        self._adjust_count = 0
        self._reject_count = 0
        self._row_count = 0
        self._rejected_row_count = 0
        self._factor_sum = 0.0
        self._last_adjustment = None
        self._weight_fn = self._build_weight_function(cfg)
        self.iterative_ekf = (
            IterativeRobustEKF(config)
            if self.method in {"glm", "madr_glm"} else None)

    def _build_weight_function(self, cfg):
        """作用：构建权重 function相关数据。

参数说明：
    cfg: 当前处理流程使用的配置字典。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if self.method == "none":
            return None
        if self.method in {"glm", "madr_glm"}:
            defaults = {
                "min_samples": 6,
                "mad_min_samples": 4,
                "em_max_iterations": 10,
                "em_tolerance": 1.0e-3,
                "max_row_inflation": 1.0e4 if self.method == "glm" else 50.0,
                "group_inflation_cap": 0.0,
                "glm_center": "zero",
            }
            defaults.update(cfg)
            defaults["reject_factor"] = self.reject_factor
            return MixtureWeight(self.method, **{
                key: defaults[key] for key in (
                    "min_samples", "mad_min_samples", "em_max_iterations",
                    "em_tolerance", "alpha_init", "alpha_min", "alpha_max",
                "max_row_inflation", "group_inflation_cap", "glm_center",
                "mad_k", "reject_factor", "stage2_grouping")
                if key in defaults
            })
        if self.method == "igg3_quartile":
            return QuartileIGG3Weight(
                min_samples=int(cfg.get("min_samples", 4)),
                reject_factor=self.reject_factor)
        if self.method == "igg3_classic":
            return IGG3Weight(
                c0=float(cfg.get("c0", 2.0)),
                c1=float(cfg.get("c1", 5.0)))
        if self.method == "huber":
            return HuberWeight(c=float(cfg.get("c", 2.0)))
        if self.method == "median":
            return MedianWeight(
                k0=float(cfg.get("k0", 1.0)),
                k1=float(cfg.get("k1", 3.0)),
                factor_at_k1=float(cfg.get("factor_at_k1", 5.0)),
                min_samples=int(cfg.get("min_samples", 4)),
                reject_factor=self.reject_factor)
        if self.method == "madr":
            return MadRejectWeight(
                k=float(cfg.get("k", 3.0)),
                min_samples=int(cfg.get("min_samples", 4)),
                reject_factor=self.reject_factor)
        raise ValueError(f"unknown robust method: {self.method!r}")

    @property
    def weight_function(self):
        """作用：处理权重 function并返回对应结果。

        参数说明：无参数。

        输出说明：
            返回函数计算、转换或整理后的结果。"""
        return self._weight_fn

    @property
    def last_adjustment(self):
        """作用：处理last adjustment并返回对应结果。

        参数说明：无参数。

        输出说明：
            返回函数计算、转换或整理后的结果。"""
        return self._last_adjustment

    @property
    def stats(self) -> dict:
        """作用：处理stats并返回对应结果。

        参数说明：无参数。

        输出说明：
            返回 dict 类型的结果。"""
        return {
            "adjusted": self._adjust_count,
            "rejected": self._reject_count,
            "rows": self._row_count,
            "rejected_rows": self._rejected_row_count,
            "mean_variance_factor": (
                self._factor_sum / self._row_count if self._row_count else 1.0),
        }

    def applies_to(self, source: str) -> bool:
        """作用：处理applies to并返回对应结果。

        参数说明：
            source (str): 用于标识当前观测或处理来源的名称。

        输出说明：
            返回 bool 类型的结果。"""
        return self.enabled and source in self.sources

    def _nominal_variance_factors(self, count, source, observations, context):
        """作用：处理nominal 方差 factors并返回对应结果。

参数说明：
    count: 调用方传入的 count 数据，供当前处理流程使用。
    source: 用于标识当前观测或处理来源的名称。
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    context: 调用方传入的 context 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        factors = np.ones(int(count), dtype=np.float64)
        if (self.nominal_sigma_scale == 1.0 or not self.applies_to(source)
                or self.method == "none" or source != "gnss"
                or self.stage != "tc" or not isinstance(context, dict)
                or context.get("stage") != "tc" or observations is None):
            return factors
        rows = list(observations)
        if len(rows) != count:
            raise ValueError("adjust_R: observations metadata length does not match v")
        variance_factor = self.nominal_sigma_scale ** 2
        for index, row in enumerate(rows):
            ref_sat = _metadata_value(row, "ref_sat")
            has_reference = ref_sat is not None and ref_sat != "" and ref_sat != 0
            if has_reference and not _is_constraint(row):
                factors[index] = variance_factor
        return factors

    def calibrate_nominal_R(self, R, source="gnss", *, observations=None,
                            context=None):
        """作用：Apply the TC DD nominal variance scale once, before robust factors.

参数说明：
    R: 观测噪声协方差矩阵。
    source: 用于标识当前观测或处理来源的名称。
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    context: 调用方传入的 context 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        R0 = np.asarray(R, dtype=np.float64)
        if R0.ndim != 2 or R0.shape[0] != R0.shape[1]:
            raise ValueError("nominal variance calibration requires square R")
        factors = self._nominal_variance_factors(
            R0.shape[0], source, observations, context)
        if np.all(factors == 1.0):
            return R0, factors
        row_scale = np.sqrt(factors)
        calibrated = row_scale[:, None] * R0 * row_scale[None, :]
        if not np.all(np.isfinite(calibrated)):
            raise ValueError("nominal variance calibration produced non-finite R")
        return calibrated, factors

    def adjust_R(self, v_prior: np.ndarray, H: np.ndarray, R: np.ndarray,
                 P: np.ndarray | None, source: str = "gnss", *,
                 observations=None, context=None, weight_residual=None,
                 iteration_state=None, return_info: bool = False,
                 fallback_method=None):
        """作用：Inflate observation variances without changing caller-owned inputs.

Args:
    v_prior: Prior innovation, shape ``(m,)``.
    H: Design matrix, shape ``(m,n)``.
    R: Nominal observation covariance, shape ``(m,m)``.
    P: Prior state covariance, shape ``(n,n)``; ``None`` for WLS.
    source: Configured source name.
    observations: Optional per-row dicts or ``ObservationMeta`` values.
    context: Optional stage/mode metadata reserved for method routing.
    weight_residual: Optional residual used only to estimate factors.
    iteration_state: Local state owned by the iterative caller.
    return_info: Return ``AdjustmentResult`` while preserving the
        legacy ndarray return as the default.
    fallback_method: Internal method-7 fallback; both ``"madr"`` and
        ``"madr_pool"`` reuse the per-system code MAD mask.

The scalar inflation factors are applied as ``D @ R @ D`` where
``D[i,i] = sqrt(factor[i])`` so existing DD correlations are retained.

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if fallback_method is not None and not (
                self.method == "madr_glm"
                and fallback_method in {"madr", "madr_pool"}):
            raise ValueError("MAD fallback is only supported for method 7")
        if not self.applies_to(source) or self.method == "none":
            ones = np.ones(np.asarray(v_prior).size)
            result = AdjustmentResult(
                R=R, factors=ones, usable=True, status="passthrough",
                method=self.method, source=source,
                nominal_variance_factors=ones.copy(),
                total_variance_factors=ones.copy())
            self._last_adjustment = result
            return result if return_info else R

        v = np.asarray(v_prior, dtype=np.float64).reshape(-1)
        H = np.asarray(H, dtype=np.float64)
        R0 = np.asarray(R, dtype=np.float64)
        if H.ndim != 2 or H.shape[0] != v.size:
            raise ValueError("adjust_R: H must have shape (n_observations, n_states)")
        if R0.shape != (v.size, v.size):
            raise ValueError("adjust_R: R dimensions do not match v")
        if not np.all(np.isfinite(v)) or not np.all(np.isfinite(H)) \
                or not np.all(np.isfinite(R0)):
            raise ValueError("adjust_R: v, H, and R must contain finite values")
        if not np.allclose(R0, R0.T, rtol=1e-10, atol=1e-12):
            raise ValueError("adjust_R: R must be symmetric positive definite")
        try:
            np.linalg.cholesky(R0)
        except np.linalg.LinAlgError as exc:
            raise ValueError("adjust_R: R must be positive definite") from exc
        if observations is not None:
            observations = list(observations)
            if len(observations) != v.size:
                raise ValueError("adjust_R: observations metadata length does not match v")
            physical = np.array([not _is_constraint(row) for row in observations], dtype=bool)
        else:
            physical = np.ones(v.size, dtype=bool)
        R0, nominal_factors = self.calibrate_nominal_R(
            R0, source, observations=observations, context=context)
        if P is None:
            S0 = R0
        else:
            P0 = np.asarray(P, dtype=np.float64)
            if P0.shape != (H.shape[1], H.shape[1]):
                raise ValueError("adjust_R: P dimensions do not match H")
            if not np.all(np.isfinite(P0)):
                raise ValueError("adjust_R: P must contain finite values")
            S0 = H @ P0 @ H.T + R0
        diagonal = np.diag(S0)
        if diagonal.size != v.size or np.any(~np.isfinite(diagonal)) \
                or np.any(diagonal <= 0.0):
            raise ValueError("adjust_R: innovation variances must be finite and positive")
        standardized = np.abs(v) / np.sqrt(diagonal)
        residual = v if weight_residual is None else np.asarray(
            weight_residual, dtype=np.float64).reshape(-1)
        if residual.size != v.size or not np.all(np.isfinite(residual)):
            raise ValueError("adjust_R: weight_residual dimensions/values are invalid")

        if self.method == "madr_glm" and self.stage == "tc" and source == "gnss":
            observations = _adaptive_pool_code_observations(
                observations, threshold=self.adaptive_pool_threshold,
                stage2_grouping=self.stage2_grouping)

        factors = np.ones(v.size, dtype=np.float64)
        group_status = {}
        mad_details = {}
        if fallback_method in {"madr", "madr_pool"}:
            if iteration_state is None:
                iteration_state = IterationState()
            keep, group_status, mad_details = _system_mad_mask(
                residual, observations, k=self._weight_fn.mad_k,
                min_samples=self._weight_fn.mad_min_samples,
                iteration_state=iteration_state)
            factors = np.where(keep, 1.0, self.reject_factor)
        elif self.method == "igg3_classic":
            factors = self._weight_fn.compute(standardized)
        elif self.method == "huber":
            factors = self._weight_fn.compute(standardized)
        elif self.method == "igg3_quartile":
            factors[physical] = self._weight_fn.compute(residual[physical])
            group_status["all"] = self._scale_status(
                residual[physical], self._weight_fn.min_samples)
        elif self.method == "madr":
            # Method 5 retains its historical observation-level grouping for
            # every physical observation kind. Method 7 uses the separate
            # per-system code MAD Stage 1 below.
            for key, indices in _group_observations(observations, v.size):
                group_residual = residual[indices]
                status = self._scale_status(
                    group_residual, self._weight_fn.min_samples)
                group_status[key] = status
                factors[indices] = self._weight_fn.compute(group_residual)
                if status == "ready":
                    median = float(np.median(group_residual))
                    sigma = 1.4826 * float(np.median(
                        np.abs(group_residual - median)))
                    for row_index in indices:
                        mad_z = float(abs(residual[row_index] - median) / sigma)
                        mad_details[int(row_index)] = {
                            "group_size": int(indices.size),
                            "median_m": median,
                            "mad_sigma_m": sigma,
                            "mad_z": mad_z,
                            "rejected": bool(mad_z > self._weight_fn.k),
                            "scale_source": "observation",
                        }
        elif self.method == "median":
            min_samples = int(getattr(self._weight_fn, "min_samples", 1))
            for key, indices in _group_observations(observations, v.size):
                status = self._scale_status(residual[indices], min_samples)
                group_status[key] = status
                if status != "ready":
                    continue
                factors[indices] = self._weight_fn.compute(residual[indices])
        elif (self.method == "madr_glm"
              and self._weight_fn.stage2_grouping == "compatible_pool"):
            if iteration_state is None:
                iteration_state = IterationState()
            stage1_keep, _stage1_status, _stage1_details = _system_mad_mask(
                residual, observations, k=self._weight_fn.mad_k,
                min_samples=self._weight_fn.mad_min_samples,
                iteration_state=iteration_state)
            for key, indices in _compatible_pool_observations(observations, v.size):
                group_factors, status = \
                    self._weight_fn.compute_compatible_pool(
                        residual[indices], np.diag(R0)[indices],
                        stage1_keep[indices], iteration_state, key)
                factors[indices] = group_factors
                group_status[key] = status
        else:
            if iteration_state is None:
                iteration_state = IterationState()
            stage1_keep = None
            if self.method == "madr_glm":
                stage1_keep, _stage1_status, _stage1_details = _system_mad_mask(
                    residual, observations, k=self._weight_fn.mad_k,
                    min_samples=self._weight_fn.mad_min_samples,
                    iteration_state=iteration_state)
            stage2_groups = (
                _system_type_observations(observations, v.size)
                if self.stage2_grouping == "system_type"
                else _group_observations(observations, v.size))
            for key, indices in stage2_groups:
                group_factors, status = \
                    self._weight_fn.compute_group(
                        residual[indices], np.diag(R0)[indices],
                        iteration_state, key,
                        stage1_keep=(stage1_keep[indices]
                                     if stage1_keep is not None else None))
                factors[indices] = group_factors
                group_status[key] = status

        factors = np.asarray(factors, dtype=np.float64)
        if factors.shape != v.shape or not np.all(np.isfinite(factors)):
            raise ValueError("adjust_R: weight function returned invalid factors")
        if self.downweight_trigger > 0.0 and self.method in {"glm", "madr_glm"}:
            # P2.2 trigger: kept rows with a small prior standardized
            # innovation stay at factor 1 regardless of the mixture weight.
            mild = (standardized <= self.downweight_trigger) \
                & (factors < self.reject_factor)
            factors[mild] = 1.0
        if self.max_r_inflation > 1.0:
            # P2.1 protective cap on the effective R amplification of kept
            # rows; hard-rejected rows keep the reject factor untouched.
            cappable = factors < self.reject_factor
            factors[cappable] = np.clip(
                factors[cappable], 1.0, self.max_r_inflation)
        factors = np.clip(factors, 1.0, self.max_inflation)
        factors[~physical] = 1.0
        scale = np.sqrt(factors)
        R_new = scale[:, None] * R0 * scale[None, :]
        R_new = 0.5 * (R_new + R_new.T)
        rejected_rows = physical & (factors > 1.0) & (
            factors >= min(self.reject_factor, self.max_inflation))
        rejected = bool(np.any(rejected_rows))
        statuses = set(group_status.values())
        all_rejected = bool(not np.any(physical) or np.all(
            rejected_rows[physical]))
        if all_rejected:
            status = "rejected"
        elif len(statuses) == 1 and "insufficient_samples" in statuses:
            status = "insufficient_samples"
        elif len(statuses) == 1 and "degenerate_scale" in statuses:
            status = "degenerate_scale"
        else:
            status = "rejected" if rejected else "adjusted"
        self._adjust_count += 1
        self._row_count += int(factors.size)
        self._rejected_row_count += int(np.count_nonzero(rejected_rows))
        self._factor_sum += float(np.sum(factors))
        if rejected:
            self._reject_count += 1
            if self.log_adjustments:
                logger.info("robust[%s]: reject std_res=%s", source,
                            np.array2string(standardized, precision=2))
        elif self.log_adjustments and np.any(factors > 1.0):
            logger.debug("robust[%s]: std_res=%s factors=%s", source,
                         np.array2string(standardized, precision=2),
                         np.array2string(factors, precision=2))

        result = AdjustmentResult(
            R=R_new, factors=factors, usable=not all_rejected, status=status,
            method=self.method, source=source,
            standardized_residuals=standardized,
            group_status=group_status,
            reason="all_observations_rejected" if all_rejected else None,
            nominal_variance_factors=nominal_factors.copy(),
            total_variance_factors=(nominal_factors * factors).copy(),
            mad_details=mad_details,
        )
        self._last_adjustment = result
        return result if return_info else R_new

    @staticmethod
    def _scale_status(residual, min_samples):
        """作用：缩放状态相关数据。

参数说明：
    residual: 调用方传入的 residual 数据，供当前处理流程使用。
    min_samples: 调用方传入的 min_samples 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if residual.size < min_samples:
            return "insufficient_samples"
        median = float(np.median(residual))
        sigma = 1.4826 * float(np.median(np.abs(residual - median)))
        return "ready" if sigma > np.finfo(float).eps else "degenerate_scale"


def build_robust_estimator(config: dict, stage: str | None = None):
    """作用：Return no estimator when robust processing is absent or disabled.

参数说明：
    config (dict): 运行配置字典，包含当前模块所需的选项。
    stage (str | None): str | None 类型的 stage 输入，供本函数执行对应处理。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    cfg = (config or {}).get("robust", {}) or {}
    if not cfg:
        return None
    estimator = RobustEstimator(config, stage=stage)
    return estimator if estimator.enabled else None


def build_innovation_monitor(config: dict, stage: str | None = None):
    """作用：Build an independent monitor even when robust weighting is disabled.

参数说明：
    config (dict): 运行配置字典，包含当前模块所需的选项。
    stage (str | None): str | None 类型的 stage 输入，供本函数执行对应处理。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    cfg = (config or {}).get("innovation_monitor", {}) or {}
    if not cfg or not bool(cfg.get("enabled", False)):
        return None
    stages = set(cfg.get("stages", []))
    if stage is not None and stages and stage not in stages:
        return None
    return InnovationMonitor(config)
