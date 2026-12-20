"""Shared, lightweight metadata for robust measurement reweighting."""

from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass(frozen=True)
class ObservationMeta:
    """Stable labels for one scalar row in a measurement update."""

    row_id: Any = None
    kind: str = ""
    system: str = ""
    sat: Any = None
    ref_sat: Any = None
    frequency: Any = None
    unit: str = ""
    group_id: Any = None
    is_constraint: bool = False


@dataclass
class AdjustmentResult:
    """R adjustment and row-level diagnostics returned on request."""

    R: np.ndarray
    factors: np.ndarray
    usable: bool
    status: str
    method: str
    source: str
    standardized_residuals: np.ndarray | None = None
    group_status: dict = field(default_factory=dict)
    reason: str | None = None
    nominal_variance_factors: np.ndarray | None = None
    total_variance_factors: np.ndarray | None = None
    # Per-row MAD rejection diagnostics for method 5, keyed by row index:
    # {int: {"group_size", "median_m", "mad_sigma_m", "mad_z"}}.
    mad_details: dict = field(default_factory=dict)


@dataclass
class IterationState:
    """Mutable scale/EM cache scoped to one robust EKF update attempt."""

    groups: dict = field(default_factory=dict)
    iteration: int = 0
