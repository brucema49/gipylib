"""Optional, pre-adjustment GNSS innovation statistics and CSV output."""

import csv
from collections import deque
import json
from pathlib import Path

import numpy as np


_COLUMNS = (
    "epoch_id", "attempt_id", "stage", "mode", "source", "direction",
    "residual_kind", "timestamp", "row_id", "kind", "system", "sat",
    "ref_sat", "frequency", "unit", "innovation", "R0_diag", "S0_diag",
    "standardized_innovation", "standardized_residual", "NIS",
    "diagnostic_status", "window_epoch_count", "windowed_ws", "windowed_wi",
    "window_common_rows", "final_status", "effective_method",
    "fallback_reason",
)


def _row_value(row, name, default=""):
    """作用：处理行 value并返回对应结果。

参数说明：
    row: 调用方传入的 row 数据，供当前处理流程使用。
    name: 用于标识工作线程的名称。
    default: 调用方传入的 default 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
    if isinstance(row, dict):
        return row.get(name, default)
    return getattr(row, name, default)


def _empty_window_statistics():
    """作用：处理empty 窗口 统计量并返回对应结果。

    参数说明：无参数。

    输出说明：
        返回函数计算、转换或整理后的结果。"""
    return {
        "window_epoch_count": 0,
        "windowed_ws": None,
        "windowed_wi": None,
        "window_common_rows": 0,
    }


class InnovationMonitor:
    """Record raw prior innovations independently from robust weighting."""

    def __init__(self, config: dict | None = None):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            config (dict | None): 运行配置字典，包含当前模块所需的选项。

        输出说明：
            无返回值；函数执行结果为 None。"""
        cfg = (config or {}).get("innovation_monitor", {}) or {}
        self.enabled = bool(cfg.get("enabled", False))
        self.sources = set(cfg.get("sources", ["gnss"]))
        self.stages = set(cfg.get("stages", []))
        self.window_seconds = float(cfg.get("window_seconds", 30.0))
        self.window_size = max(1, min(int(cfg.get("window_size", 10)), 10))
        self.min_samples = max(1, min(
            int(cfg.get("min_samples", self.window_size)), self.window_size))
        self.output_csv = cfg.get("output_csv")
        self.output_jsonl = cfg.get("output_jsonl")
        self._pending = {}
        # A monitor may observe multiple GNSS modes and filtering directions.
        # Keep their windows separate; a reference/dimension change resets only
        # the active sequence for that stage/mode/source/direction.
        self._windows = {}
        self._window_signatures = {}
        self._seen_epochs = set()
        self._last_segment_key = None
        self._invalid_nis_count = 0
        self._closed = False

    def observe(self, *, epoch_id, attempt_id, stage, mode, source, timestamp,
                innovation, H, R, P, observations=None,
                residual_kind="innovation", direction="forward"):
        """作用：记录观测当前对象或数据。

参数说明：
    epoch_id: 调用方传入的 epoch_id 数据，供当前处理流程使用。
    attempt_id: 调用方传入的 attempt_id 数据，供当前处理流程使用。
    stage: 调用方传入的 stage 数据，供当前处理流程使用。
    mode: 调用方传入的 mode 数据，供当前处理流程使用。
    source: 用于标识当前观测或处理来源的名称。
    timestamp: 数据对应的时间戳，单位由调用方约定。
    innovation: 调用方传入的 innovation 数据，供当前处理流程使用。
    H: 观测模型的设计矩阵。
    R: 观测噪声协方差矩阵。
    P: 状态误差协方差矩阵。
    observations: 调用方传入的 observations 数据，供当前处理流程使用。
    residual_kind: 调用方传入的 residual_kind 数据，供当前处理流程使用。
    direction: 调用方传入的 direction 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if not self.enabled or self._closed:
            return None
        if source not in self.sources or (self.stages and stage not in self.stages):
            return None
        residual_kind = str(residual_kind).strip().lower()
        if residual_kind not in {"innovation", "measurement_residual"}:
            raise ValueError(f"unsupported residual_kind: {residual_kind}")
        direction = str(direction).strip().lower() or "forward"

        v = np.asarray(innovation, dtype=np.float64).reshape(-1)
        design = np.asarray(H, dtype=np.float64)
        R0 = np.asarray(R, dtype=np.float64)
        if design.shape[0] != v.size or R0.shape != (v.size, v.size):
            raise ValueError("innovation monitor dimensions are inconsistent")
        if P is None:
            S0 = R0.copy()
        else:
            P0 = np.asarray(P, dtype=np.float64)
            if design.shape[1] != P0.shape[0] or P0.shape[0] != P0.shape[1]:
                raise ValueError("innovation monitor P dimensions are inconsistent")
            S0 = design @ P0 @ design.T + R0
        S0 = 0.5 * (S0 + S0.T)
        diagonal = np.diag(S0)
        finite_input = np.all(np.isfinite(v)) and np.all(np.isfinite(S0))
        valid_diagonal = finite_input and np.all(diagonal > 0.0)
        standardized = (
            np.abs(v) / np.sqrt(diagonal) if valid_diagonal
            else np.full(v.size, np.nan, dtype=np.float64))

        if residual_kind == "measurement_residual":
            # A WLS residual has no KF prior covariance. R can still provide a
            # per-row standardized residual, but its quadratic form is not NIS.
            nis = None
            diagnostic_status = (
                "not_prior_innovation" if valid_diagonal
                else "not_prior_innovation_invalid_variance")
        elif not finite_input:
            nis = None
            diagnostic_status = "non_finite_input"
        elif not valid_diagonal:
            nis = None
            diagnostic_status = "non_positive_variance"
        else:
            try:
                np.linalg.cholesky(S0)
                nis = float(v @ np.linalg.solve(S0, v))
                diagnostic_status = "ok"
            except np.linalg.LinAlgError:
                # A monitor is observational and must never abort navigation.
                nis = None
                diagnostic_status = "non_positive_definite_S0"

        meta = list(observations) if observations is not None else [{} for _ in v]
        if len(meta) != v.size:
            raise ValueError("innovation monitor metadata length does not match v")
        rows = []
        code_indices = []
        row_keys = []
        for index, item in enumerate(meta):
            kind = str(_row_value(item, "kind", "")).lower()
            if kind == "code" and _row_value(item, "sat", None) is not None:
                code_indices.append(index)
                # DD row identity includes the reference satellite; without it,
                # a changed DD basis can masquerade as the same measurement.
                row_keys.append(tuple(_row_value(item, name, "") for name in (
                    "system", "sat", "ref_sat", "frequency", "unit")))
            rows.append({
                "epoch_id": epoch_id, "attempt_id": attempt_id,
                "stage": stage, "mode": mode, "source": source,
                "direction": direction, "residual_kind": residual_kind,
                "timestamp": float(timestamp),
                "row_id": _row_value(item, "row_id", index),
                "kind": _row_value(item, "kind"),
                "system": _row_value(item, "system"),
                "sat": _row_value(item, "sat"),
                "ref_sat": _row_value(item, "ref_sat"),
                "frequency": _row_value(item, "frequency"),
                "unit": _row_value(item, "unit"),
                "innovation": float(v[index]),
                "R0_diag": float(R0[index, index]),
                "S0_diag": float(diagonal[index]),
                "standardized_innovation": (
                    float(standardized[index])
                    if residual_kind == "innovation"
                    and np.isfinite(standardized[index]) else None),
                "standardized_residual": (
                    float(standardized[index])
                    if np.isfinite(standardized[index]) else None),
                "NIS": nis,
                "diagnostic_status": diagnostic_status,
                "window_epoch_count": 0,
                "windowed_ws": None,
                "windowed_wi": None,
                "window_common_rows": 0,
                "final_status": "pending",
                "effective_method": "",
                "fallback_reason": "",
            })

        segment_key = (stage, mode, source, direction)
        window_stats = _empty_window_statistics()
        # WLS residuals are useful diagnostics, but cannot seed KF NIS or the
        # KF code-residual WS/WI window.
        if residual_kind == "innovation":
            epoch_key = segment_key + (epoch_id,)
            if nis is None and epoch_key not in self._seen_epochs:
                self._invalid_nis_count += 1
            if epoch_key not in self._seen_epochs:
                if not code_indices:
                    self._reset_window(segment_key)
                else:
                    code_covariance = S0[np.ix_(code_indices, code_indices)]
                    try:
                        np.linalg.cholesky(code_covariance)
                        valid_code_covariance = bool(
                            np.all(np.isfinite(code_covariance))
                            and np.all(np.isfinite(v[code_indices])))
                    except np.linalg.LinAlgError:
                        valid_code_covariance = False
                    if not valid_code_covariance:
                        self._reset_window(segment_key)
                    else:
                        reference_signature = tuple(sorted({
                            (str(_row_value(meta[index], "system", "")),
                             str(_row_value(meta[index], "frequency", "")),
                             str(_row_value(meta[index], "unit", "")),
                             str(_row_value(meta[index], "ref_sat", "")))
                            for index in code_indices
                        }))
                        shape_signature = (v.size, reference_signature)
                        previous_signature = self._window_signatures.get(
                            segment_key)
                        if (previous_signature is not None
                                and previous_signature != shape_signature):
                            self._reset_window(segment_key)
                        self._window_signatures[segment_key] = shape_signature
                        window = self._windows.setdefault(segment_key, deque())
                        snapshot = {
                            "epoch_key": epoch_key,
                            "timestamp": float(timestamp), "nis": nis,
                            "spoofing_innovation": v[code_indices].copy(),
                            "spoofing_S0": code_covariance.copy(),
                            "row_keys": row_keys,
                        }
                        window.append(snapshot)
                        self._seen_epochs.add(epoch_key)
                        self._last_segment_key = segment_key
                        self._prune_window(segment_key, float(timestamp))
            if segment_key in self._windows:
                self._last_segment_key = segment_key
                window_stats = self._window_statistics(
                    self._windows[segment_key])

        for row in rows:
            row.update(window_stats)
        record = {
            "nis": nis,
            "residual_kind": residual_kind,
            "standardized_innovation": (
                standardized.copy() if residual_kind == "innovation" else None),
            "standardized_residual": standardized.copy(),
            "diagnostic_status": diagnostic_status,
            **window_stats,
            "rows": rows,
        }
        self._pending[attempt_id] = record
        return record

    def finalize(self, attempt_id, *, status, method="", fallback_reason=""):
        """作用：汇总并结束当前对象或数据。

参数说明：
    attempt_id: 调用方传入的 attempt_id 数据，供当前处理流程使用。
    status: 调用方传入的 status 数据，供当前处理流程使用。
    method: 调用方传入的 method 数据，供当前处理流程使用。
    fallback_reason: 调用方传入的 fallback_reason 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        record = self._pending.pop(attempt_id, None)
        if record is None:
            return False
        for row in record["rows"]:
            row["final_status"] = str(status)
            row["effective_method"] = str(method)
            row["fallback_reason"] = str(fallback_reason or "")
        self._write_rows(record["rows"])
        return True

    def summary(self):
        """作用：处理摘要并返回对应结果。

        参数说明：无参数。

        输出说明：
            返回函数计算、转换或整理后的结果。"""
        entries = [entry for window in self._windows.values()
                   for entry in window]
        nis_values = [entry["nis"] for entry in entries
                      if entry["nis"] is not None]
        window = self._windows.get(self._last_segment_key, ())
        window_stats = self._window_statistics(window)
        return {
            "epochs": len(nis_values),
            "mean_nis": (float(np.mean(nis_values)) if nis_values else None),
            "min_samples": self.min_samples,
            "ready": len(nis_values) >= self.min_samples,
            "invalid_nis_epochs": self._invalid_nis_count,
            **window_stats,
        }

    def close(self):
        """作用：关闭文件或其他运行资源并释放资源。

        参数说明：无参数。

        输出说明：
            无返回值；函数执行结果为 None。"""
        if self._closed:
            return
        for attempt_id in list(self._pending):
            self.finalize(attempt_id, status="unfinished")
        self._closed = True

    def _reset_window(self, segment_key):
        """作用：重置窗口相关数据。

参数说明：
    segment_key: 调用方传入的 segment_key 数据，供当前处理流程使用。

输出说明：
    无返回值；函数执行结果为 None。"""
        window = self._windows.pop(segment_key, None)
        if window is not None:
            for entry in window:
                self._seen_epochs.discard(entry["epoch_key"])
        self._window_signatures.pop(segment_key, None)

    def _prune_window(self, segment_key, timestamp):
        """作用：处理prune 窗口并返回对应结果。

参数说明：
    segment_key: 调用方传入的 segment_key 数据，供当前处理流程使用。
    timestamp: 数据对应的时间戳，单位由调用方约定。

输出说明：
    无返回值；函数执行结果为 None。"""
        window = self._windows.get(segment_key)
        if window is None:
            return
        direction = segment_key[-1]
        if direction == "backward":
            while (window and window[0]["timestamp"] - timestamp
                   > self.window_seconds):
                self._seen_epochs.discard(window.popleft()["epoch_key"])
        else:
            cutoff = timestamp - self.window_seconds
            while window and window[0]["timestamp"] < cutoff:
                self._seen_epochs.discard(window.popleft()["epoch_key"])
        while len(window) > self.window_size:
            self._seen_epochs.discard(window.popleft()["epoch_key"])
        if not window:
            self._windows.pop(segment_key, None)
            self._window_signatures.pop(segment_key, None)

    def _window_statistics(self, window):
        """作用：处理窗口 统计量并返回对应结果。

参数说明：
    window: 调用方传入的 window 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        count = len(window)
        stats = _empty_window_statistics()
        stats["window_epoch_count"] = count
        if count < self.window_size:
            return stats

        ws_values = []
        for entry in window:
            residual = entry["spoofing_innovation"]
            covariance = entry["spoofing_S0"]
            ws_values.append(float(
                residual @ np.linalg.solve(covariance, residual)))
        stats["windowed_ws"] = float(sum(ws_values))

        common_keys = None
        row_maps = []
        for entry in window:
            mapping = {}
            for index, key in enumerate(entry["row_keys"]):
                mapping.setdefault(key, index)
            row_maps.append(mapping)
            common_keys = (set(mapping) if common_keys is None
                           else common_keys.intersection(mapping))
        common = sorted(common_keys or (), key=repr)
        stats["window_common_rows"] = len(common)
        if not common:
            return stats

        sum_precision = np.zeros((len(common), len(common)), dtype=np.float64)
        sum_precision_innovation = np.zeros(len(common), dtype=np.float64)
        for entry, mapping in zip(window, row_maps):
            indices = [mapping[key] for key in common]
            covariance = entry["spoofing_S0"][np.ix_(indices, indices)]
            innovation = entry["spoofing_innovation"][indices]
            precision = np.linalg.solve(
                covariance, np.eye(len(indices), dtype=np.float64))
            sum_precision += precision
            sum_precision_innovation += precision @ innovation
        if np.linalg.matrix_rank(sum_precision) == len(common):
            window_covariance = np.linalg.solve(
                sum_precision, np.eye(len(common), dtype=np.float64))
            stats["windowed_wi"] = float(
                sum_precision_innovation @ window_covariance
                @ sum_precision_innovation)
        return stats

    def _write_rows(self, rows):
        """作用：写入rows相关数据。

参数说明：
    rows: 调用方传入的 rows 数据，供当前处理流程使用。

输出说明：
    无返回值；函数执行结果为 None。"""
        if not rows:
            return
        if self.output_csv:
            path = Path(self.output_csv)
            path.parent.mkdir(parents=True, exist_ok=True)
            exists = path.exists() and path.stat().st_size > 0
            with path.open("a", newline="", encoding="utf-8") as handle:
                writer = csv.DictWriter(handle, fieldnames=_COLUMNS)
                if not exists:
                    writer.writeheader()
                writer.writerows(rows)
        if self.output_jsonl:
            path = Path(self.output_jsonl)
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a", encoding="utf-8") as handle:
                for row in rows:
                    handle.write(json.dumps(
                        row, ensure_ascii=False,
                        default=lambda value: (
                            value.item() if isinstance(value, np.generic)
                            else str(value))) + "\n")
