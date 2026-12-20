"""抗差权函数。

按方法输入标准化新息或原始残差，输出 **R 的方差膨胀因子** `rfact`
（>= 1，越大越降权）。

参考:
- GINav ``ddres_rtkins`` IGG-3 段 (L181-215)
- Yang YuanXi, IGG-3 模型
"""
from abc import ABC, abstractmethod

import numpy as np


class WeightFunction(ABC):
    """权函数抽象基类。

    输入: 标准化残差 std_res (n_obs,)  (非负)
    输出: 膨胀因子 rfact (n_obs,)
        - rfact = 1      : 正常观测, 不调整
        - rfact > 1      : 降权观测 (可疑)
        - rfact = 很大   : 等效剔除
    """

    @abstractmethod
    def compute(self, std_res: np.ndarray) -> np.ndarray:
        """作用：计算膨胀因子。

参数说明：
    std_res (np.ndarray): np.ndarray 类型的 std_res 输入，供本函数执行对应处理。

输出说明：
    返回 np.ndarray 类型的结果。"""
        ...


class IGG3Weight(WeightFunction):
    """IGG-3 权函数 (三段)。

    参考 GINav ddres_rtkins:

      |u| <= c0              :  rfact = 1
      c0 < |u| <= c1         :  rfact = (|u|/c0) · ((c1−c0)/(c1−|u|))²
      |u| >  c1              :  rfact = REJECT_FACTOR (等效剔除)

    在 |u| = c0 处连续 (=1)，|u| → c1⁻ 时单调发散到剔除。
    """

    REJECT_FACTOR = 1.0e6

    def __init__(self, c0: float = 2.0, c1: float = 5.0):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            c0 (float): float 类型的 c0 输入，供本函数执行对应处理。
            c1 (float): float 类型的 c1 输入，供本函数执行对应处理。

        输出说明：
            无返回值；函数执行结果为 None。"""
        if not np.all(np.isfinite([c0, c1])) or not 0.0 < c0 < c1:
            raise ValueError("IGG3 requires 0 < c0 < c1")
        self.c0 = float(c0)
        self.c1 = float(c1)

    def compute(self, std_res: np.ndarray) -> np.ndarray:
        """作用：计算当前对象或数据。

        参数说明：
            std_res (np.ndarray): np.ndarray 类型的 std_res 输入，供本函数执行对应处理。

        输出说明：
            返回 np.ndarray 类型的结果。"""
        u = np.abs(np.asarray(std_res, dtype=np.float64))
        rfact = np.ones_like(u)
        mid = (u > self.c0) & (u < self.c1)
        if np.any(mid):
            um = u[mid]
            ratio = (self.c1 - self.c0) / np.maximum(self.c1 - um, 1e-12)
            rfact[mid] = (um / self.c0) * ratio * ratio
        rfact[u >= self.c1] = self.REJECT_FACTOR
        return rfact


class HuberWeight(WeightFunction):
    """Huber 权函数 (两段)。

    Huber 的观测权为 `w = 1` (|u| <= c) 或 `w = c/|u|` (|u| > c)。
    换算成 `R` 的膨胀因子 `rfact = 1/w`:

      |u| <= c   :  rfact = 1
      |u| >  c   :  rfact = |u| / c
    """

    def __init__(self, c: float = 2.0):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            c (float): float 类型的 c 输入，供本函数执行对应处理。

        输出说明：
            无返回值；函数执行结果为 None。"""
        if not np.isfinite(c) or c <= 0.0:
            raise ValueError("Huber threshold c must be positive")
        self.c = float(c)

    def compute(self, std_res: np.ndarray) -> np.ndarray:
        """作用：计算当前对象或数据。

        参数说明：
            std_res (np.ndarray): np.ndarray 类型的 std_res 输入，供本函数执行对应处理。

        输出说明：
            返回 np.ndarray 类型的结果。"""
        u = np.abs(np.asarray(std_res, dtype=np.float64))
        return np.maximum(1.0, u / self.c)


class QuartileIGG3Weight(WeightFunction):
    """C reference method 1: derive IGG-3 cutoffs from |residual| quartiles."""

    REJECT_FACTOR = IGG3Weight.REJECT_FACTOR

    def __init__(self, min_samples: int = 4, reject_factor: float = REJECT_FACTOR):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            min_samples (int): int 类型的 min_samples 输入，供本函数执行对应处理。
            reject_factor (float): float 类型的 reject_factor 输入，供本函数执行对应处理。

        输出说明：
            无返回值；函数执行结果为 None。"""
        if min_samples < 1 or not np.isfinite(reject_factor) or reject_factor < 1:
            raise ValueError("quartile requires positive samples and finite rejection factor >= 1")
        self.min_samples = int(min_samples)
        self.reject_factor = float(reject_factor)

    def compute(self, residual: np.ndarray) -> np.ndarray:
        """作用：计算当前对象或数据。

        参数说明：
            residual (np.ndarray): np.ndarray 类型的 residual 输入，供本函数执行对应处理。

        输出说明：
            返回 np.ndarray 类型的结果。"""
        values = np.abs(np.asarray(residual, dtype=np.float64))
        factors = np.ones_like(values)
        if values.size < self.min_samples or not np.all(np.isfinite(values)):
            return factors
        ordered = np.sort(values)
        q1 = float(ordered[int(0.25 * (len(ordered) - 1))])
        q3 = float(ordered[int(0.75 * (len(ordered) - 1))])
        iqr = q3 - q1
        ek0 = min(abs(q1), abs(q3))
        ek1 = min(abs(q1 - 3.0 * iqr), abs(q3 + 3.0 * iqr))
        if ek0 <= 0.0 or ek1 <= ek0:
            return factors
        below = values <= ek0
        above = values >= ek1
        middle = ~(below | above)
        factors[above] = self.reject_factor
        if np.any(middle):
            t = (ek1 - values[middle]) / (ek1 - ek0)
            weight = (ek0 / np.maximum(values[middle], np.finfo(float).tiny)) * t * t
            factors[middle] = 1.0 / np.maximum(weight, 1.0 / self.reject_factor)
        return np.clip(factors, 1.0, self.reject_factor)


class MedianWeight(WeightFunction):
    """C reference method 4: median/MAD graded variance inflation."""

    def __init__(self, k0: float = 1.0, k1: float = 3.0,
                 factor_at_k1: float = 5.0, min_samples: int = 4,
                 reject_factor: float = IGG3Weight.REJECT_FACTOR):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            k0 (float): float 类型的 k0 输入，供本函数执行对应处理。
            k1 (float): float 类型的 k1 输入，供本函数执行对应处理。
            factor_at_k1 (float): float 类型的 factor_at_k1 输入，供本函数执行对应处理。
            min_samples (int): int 类型的 min_samples 输入，供本函数执行对应处理。
            reject_factor (float): float 类型的 reject_factor 输入，供本函数执行对应处理。

        输出说明：
            无返回值；函数执行结果为 None。"""
        if (not np.all(np.isfinite([k0, k1, factor_at_k1, reject_factor]))
                or k0 <= 0 or k1 <= k0 or factor_at_k1 < 1
                or min_samples < 1 or reject_factor < 1):
            raise ValueError("median requires 0 < k0 < k1 and factor_at_k1 >= 1")
        self.k0 = float(k0)
        self.k1 = float(k1)
        self.factor_at_k1 = float(factor_at_k1)
        self.min_samples = int(min_samples)
        self.reject_factor = float(reject_factor)

    def compute(self, residual: np.ndarray) -> np.ndarray:
        """作用：计算当前对象或数据。

        参数说明：
            residual (np.ndarray): np.ndarray 类型的 residual 输入，供本函数执行对应处理。

        输出说明：
            返回 np.ndarray 类型的结果。"""
        values = np.asarray(residual, dtype=np.float64)
        factors = np.ones_like(values)
        if values.size < self.min_samples or not np.all(np.isfinite(values)):
            return factors
        median = float(np.median(values))
        sigma = 1.4826 * float(np.median(np.abs(values - median)))
        if sigma <= np.finfo(float).eps:
            return factors
        z = np.abs(values - median) / sigma
        middle = (z > self.k0) & (z <= self.k1)
        above = z > self.k1
        factors[middle] = 1.0 + (self.factor_at_k1 - 1.0) * (
            (z[middle] - self.k0) / (self.k1 - self.k0))
        factors[above] = self.reject_factor
        return np.clip(factors, 1.0, self.reject_factor)


class MadRejectWeight(WeightFunction):
    """C reference method 5: reject rows beyond a median/MAD cutoff."""

    REJECT_FACTOR = IGG3Weight.REJECT_FACTOR

    def __init__(self, k: float = 3.0, min_samples: int = 4,
                 reject_factor: float = REJECT_FACTOR):
        """作用：初始化对象并保存后续处理所需的参数。

        参数说明：
            k (float): float 类型的 k 输入，供本函数执行对应处理。
            min_samples (int): int 类型的 min_samples 输入，供本函数执行对应处理。
            reject_factor (float): float 类型的 reject_factor 输入，供本函数执行对应处理。

        输出说明：
            无返回值；函数执行结果为 None。"""
        if (not np.all(np.isfinite([k, reject_factor])) or k <= 0
                or min_samples < 1 or reject_factor < 1):
            raise ValueError("MAD rejection threshold k must be positive")
        self.k = float(k)
        self.min_samples = int(min_samples)
        self.reject_factor = float(reject_factor)

    def compute(self, residual: np.ndarray) -> np.ndarray:
        """作用：计算当前对象或数据。

        参数说明：
            residual (np.ndarray): np.ndarray 类型的 residual 输入，供本函数执行对应处理。

        输出说明：
            返回 np.ndarray 类型的结果。"""
        values = np.asarray(residual, dtype=np.float64)
        factors = np.ones_like(values)
        if values.size < self.min_samples or not np.all(np.isfinite(values)):
            return factors
        median = float(np.median(values))
        sigma = 1.4826 * float(np.median(np.abs(values - median)))
        if sigma <= np.finfo(float).eps:
            return factors
        factors[np.abs(values - median) / sigma > self.k] = self.reject_factor
        return factors
