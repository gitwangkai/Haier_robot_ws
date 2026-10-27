"""Offline model-boundary utilities. No hardware transport or model inference is hidden here."""
from typing import Any, Sequence
import numpy as np


def pack_observation(head_rgb: np.ndarray, wrist_rgb: np.ndarray, joint_names: Sequence[str],
                     positions: Sequence[float], stamps_s: Sequence[float], now_s: float, *,
                     max_age_s: float = 0.2, slop_s: float = 0.04) -> dict[str, Any]:
    """Pack an Octo-style B=1,T=1 observation; resize/normalization belong to the checkpoint adapter."""
    images = [np.asarray(head_rgb), np.asarray(wrist_rgb)]
    if any(x.dtype != np.uint8 or x.ndim != 3 or x.shape[-1] != 3 for x in images):
        raise ValueError('Images must be RGB uint8 HxWx3 arrays, not BGR or encoded bytes')
    times = np.asarray(stamps_s, dtype=float)
    q = np.asarray(positions, dtype=np.float32)
    if times.shape != (3,) or not np.isfinite(times).all() or not np.isfinite(now_s):
        raise ValueError('Expected head, wrist and JointState timestamps in one clock domain')
    if not np.isfinite([max_age_s, slop_s]).all() or max_age_s <= 0 or slop_s < 0:
        raise ValueError('Invalid timing limits')
    if np.ptp(times) > slop_s or now_s - times.min() > max_age_s or times.max() > now_s:
        raise ValueError('Unsynchronized, stale or future observation')
    if q.shape != (len(joint_names),) or not len(q) or len(set(joint_names)) != len(q) or not np.isfinite(q).all():
        raise ValueError('JointState requires unique ordered names and finite positions')
    return {'observation': {'image_primary': images[0][None, None],
                            'image_wrist': images[1][None, None],
                            'proprio': q[None, None],
                            'timestep_pad_mask': np.ones((1, 1), dtype=bool)},
            'joint_names': tuple(joint_names), 'stamp_s': float(times.max())}


def joint_delta_target(current: Sequence[float], delta: Sequence[float],
                       lower: Sequence[float], upper: Sequence[float], *,
                       max_delta_rad: float = 0.05) -> np.ndarray:
    """Return a bounded candidate; MoveIt collision checking is still required before execution."""
    q, d, lo, hi = [np.asarray(x, dtype=float) for x in (current, delta, lower, upper)]
    if q.ndim != 1 or not q.size or any(x.shape != q.shape for x in (d, lo, hi)):
        raise ValueError('Joint dimensions/order must agree')
    if not all(np.isfinite(x).all() for x in (q, d, lo, hi)) or not np.isfinite(max_delta_rad) or max_delta_rad <= 0:
        raise ValueError('Nonfinite data or invalid delta bound')
    if np.any(lo >= hi) or np.any(q < lo) or np.any(q > hi) or np.any(np.abs(d) > max_delta_rad):
        raise ValueError('Invalid joint limits/current state or oversized delta')
    target = q + d
    if np.any(target < lo) or np.any(target > hi):
        raise ValueError('Candidate exceeds joint limits')
    return target
