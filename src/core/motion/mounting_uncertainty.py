"""Schmidt consider covariance for fixed installation-roll uncertainty."""

from __future__ import annotations

import numpy as np


class MountingUncertainty:
    """Track one fixed roll parameter and its cross-covariance with EKF state.

    The roll parameter is represented as a consider state: it contributes to
    innovations and covariance propagation, but its Kalman gain is constrained
    to zero so the nominal installation roll is never estimated online.
    """

    def __init__(self, cross_covariance, roll_variance_rad2):
        cross = np.asarray(cross_covariance, dtype=np.float64).reshape(-1)
        variance = float(roll_variance_rad2)
        if not np.all(np.isfinite(cross)):
            raise ValueError("mounting consider cross-covariance must be finite")
        if not np.isfinite(variance) or variance < 0.0:
            raise ValueError("mounting roll variance must be finite and nonnegative")
        self.cross_covariance = cross.copy()
        self.roll_variance_rad2 = variance

    @property
    def dimension(self):
        return int(self.cross_covariance.size)

    def copy(self):
        return MountingUncertainty(
            self.cross_covariance, self.roll_variance_rad2)

    def snapshot(self):
        return self.cross_covariance.copy(), self.roll_variance_rad2

    def restore(self, snapshot):
        cross, variance = snapshot
        cross = np.asarray(cross, dtype=np.float64).reshape(-1)
        if cross.shape != self.cross_covariance.shape:
            raise ValueError("mounting consider snapshot dimension mismatch")
        if not np.all(np.isfinite(cross)) or not np.isfinite(variance) or variance < 0:
            raise ValueError("mounting consider snapshot must be finite and PSD")
        self.cross_covariance = cross.copy()
        self.roll_variance_rad2 = float(variance)

    def resize(self, dimension):
        dimension = int(dimension)
        if dimension < 0:
            raise ValueError("mounting consider dimension must be nonnegative")
        resized = np.zeros(dimension, dtype=np.float64)
        count = min(dimension, self.dimension)
        resized[:count] = self.cross_covariance[:count]
        self.cross_covariance = resized

    def propagate(self, transition):
        transition = np.asarray(transition, dtype=np.float64)
        if (transition.shape != (self.dimension, self.dimension)
                or not np.all(np.isfinite(transition))):
            raise ValueError("mounting consider transition has invalid dimensions")
        self.cross_covariance = transition @ self.cross_covariance

    def augmented_covariance(self, state_covariance):
        P = np.asarray(state_covariance, dtype=np.float64)
        if (P.shape != (self.dimension, self.dimension)
                or not np.all(np.isfinite(P))):
            raise ValueError("state covariance dimension disagrees with mounting consider state")
        return np.block([
            [P, self.cross_covariance[:, None]],
            [self.cross_covariance[None, :],
             np.array([[self.roll_variance_rad2]], dtype=np.float64)],
        ])

    def innovation_covariance(self, state_covariance, H, H_consider, R):
        P = np.asarray(state_covariance, dtype=np.float64)
        H = np.asarray(H, dtype=np.float64)
        Hc = self._coerce_consider_jacobian(H_consider, H.shape[0])
        R = np.asarray(R, dtype=np.float64)
        if (P.shape != (self.dimension, self.dimension)
                or H.ndim != 2 or H.shape[1] != self.dimension
                or R.shape != (H.shape[0], H.shape[0])
                or not all(np.all(np.isfinite(x)) for x in (P, H, Hc, R))):
            raise ValueError("invalid matrices for mounting Schmidt innovation")
        cross = self.cross_covariance[:, None]
        S = (H @ P @ H.T + H @ cross @ Hc.T
             + Hc @ cross.T @ H.T
             + self.roll_variance_rad2 * (Hc @ Hc.T) + R)
        return 0.5 * (S + S.T)

    def active_gain(self, state_covariance, H, H_consider, innovation_covariance,
                    *, projector=None):
        P = np.asarray(state_covariance, dtype=np.float64)
        H = np.asarray(H, dtype=np.float64)
        Hc = self._coerce_consider_jacobian(H_consider, H.shape[0])
        S = np.asarray(innovation_covariance, dtype=np.float64)
        if (P.shape != (self.dimension, self.dimension)
                or H.ndim != 2 or H.shape[1] != self.dimension
                or S.shape != (H.shape[0], H.shape[0])):
            raise ValueError("invalid matrices for mounting Schmidt gain")
        numerator = P @ H.T + self.cross_covariance[:, None] @ Hc.T
        gain = np.linalg.solve(S, numerator.T).T
        if projector is not None:
            projector = np.asarray(projector, dtype=np.float64)
            if projector.shape != P.shape:
                raise ValueError("gain projector dimension mismatch")
            gain = projector @ gain
        return gain

    def joseph_update(self, state_covariance, H, H_consider, R, active_gain):
        P = np.asarray(state_covariance, dtype=np.float64)
        H = np.asarray(H, dtype=np.float64)
        Hc = self._coerce_consider_jacobian(H_consider, H.shape[0])
        R = np.asarray(R, dtype=np.float64)
        K = np.asarray(active_gain, dtype=np.float64)
        if (P.shape != (self.dimension, self.dimension)
                or H.ndim != 2 or H.shape[1] != self.dimension
                or R.shape != (H.shape[0], H.shape[0])
                or K.shape != (self.dimension, H.shape[0])):
            raise ValueError("invalid matrices for mounting Schmidt Joseph update")
        P_aug = self.augmented_covariance(P)
        H_aug = np.column_stack((H, Hc))
        K_aug = np.vstack((K, np.zeros((1, H.shape[0]), dtype=np.float64)))
        I_KH = np.eye(self.dimension + 1) - K_aug @ H_aug
        updated = I_KH @ P_aug @ I_KH.T + K_aug @ R @ K_aug.T
        updated = 0.5 * (updated + updated.T)
        self.cross_covariance = updated[:-1, -1].copy()
        # K_c=0 makes this invariant analytically. Preserve the supplied value
        # exactly so round-off cannot masquerade as roll information.
        self.roll_variance_rad2 = float(P_aug[-1, -1])
        return updated[:-1, :-1]

    @staticmethod
    def _coerce_consider_jacobian(value, row_count):
        Hc = np.asarray(value, dtype=np.float64)
        if Hc.ndim == 1:
            Hc = Hc[:, None]
        if Hc.shape != (int(row_count), 1) or not np.all(np.isfinite(Hc)):
            raise ValueError("mounting roll Jacobian must be a finite one-column matrix")
        return Hc
