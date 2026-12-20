"""基于残差的抗差估计。

接口与配置见 issue/10-12GNSS抗差估计.md。权因子语义统一为 **R 的膨胀因子**:

    R_new[i, i] = R[i, i] * rfact[i],   rfact[i] >= 1

`rfact = 1` 表示不调整，`rfact >> 1` 等效剔除。注意这与"观测权"
(`w = 1/rfact`) 相反，实现时不要混淆。Huber 通过 `adjust_R` 使用 `|u|/c` 膨胀因子。
"""
from src.core.robust.robust_estimator import (
    RobustEstimator,
    build_innovation_monitor,
    build_robust_estimator,
)
from src.core.robust.innovation_monitor import InnovationMonitor
from src.core.robust.iterative_ekf import IterativeEKFResult, IterativeRobustEKF
from src.core.robust.types import AdjustmentResult, ObservationMeta
from src.core.robust.weight_function import (
    HuberWeight,
    IGG3Weight,
    WeightFunction,
    QuartileIGG3Weight,
    MedianWeight,
    MadRejectWeight,
)

__all__ = [
    "RobustEstimator",
    "build_robust_estimator",
    "build_innovation_monitor",
    "InnovationMonitor",
    "IterativeRobustEKF",
    "IterativeEKFResult",
    "AdjustmentResult",
    "ObservationMeta",
    "WeightFunction",
    "IGG3Weight",
    "HuberWeight",
    "QuartileIGG3Weight",
    "MedianWeight",
    "MadRejectWeight",
]
