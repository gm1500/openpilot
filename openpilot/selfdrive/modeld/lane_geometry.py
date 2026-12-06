"""Compare lane/path shapes on a shared horizon, independently of lateral offset.

Parallel curves agree even when E2E deliberately drives off centre. A unique
outlier needs both disagreement with the other curves and an agreeing pair;
an ambiguous fork does not get a majority vote.
"""
import numpy as np

SHAPE_AGREE = 0.35      # m variation in pairwise separation over the fit
SHAPE_DISAGREE = 0.75   # m; a deadband keeps marginal differences ambiguous


def geometry_consensus(x: np.ndarray, left: np.ndarray, right: np.ndarray,
                       path_x: np.ndarray, path_y: np.ndarray, path_std: np.ndarray | None = None,
                       end: float = 55.) -> str:
  x, left, right, path_x, path_y = (np.asarray(v, dtype=float) for v in (x, left, right, path_x, path_y))
  if (x.ndim != 1 or left.shape != x.shape or right.shape != x.shape or
      path_x.ndim != 1 or path_y.shape != path_x.shape or len(path_x) < 4 or
      not all(np.isfinite(v).all() for v in (x, path_x, path_y)) or
      np.any(np.diff(x) <= 0.) or np.any(np.diff(path_x) <= 0.)):
    return 'unavailable'
  fit = (x >= max(8., path_x[0])) & (x <= min(end, path_x[-1]))
  if np.count_nonzero(fit) < 4 or x[fit][-1] - x[fit][0] < 20.:
    return 'unavailable'
  path_std = np.asarray(path_std, dtype=float)
  if (path_std.shape != path_x.shape or not np.isfinite(path_std).all() or np.any(path_std < 0.) or
      np.max(np.interp(x[fit], path_x, path_std)) > .5):
    return 'unavailable'  # an uncertain E2E path cannot disqualify confident paint
  curves = np.array([left[fit], right[fit], np.interp(x[fit], path_x, path_y)])
  if not np.isfinite(curves).all():
    return 'unavailable'
  separation = np.ptp(curves[:, None, :] - curves[None, :, :], axis=2)
  if np.max(separation) <= SHAPE_AGREE:
    return 'all'
  for outlier, pair in ((0, (1, 2)), (1, (0, 2)), (2, (0, 1))):
    if separation[pair] <= SHAPE_AGREE and np.min(separation[outlier, list(pair)]) >= SHAPE_DISAGREE:
      return ('left', 'right', 'path')[outlier]
  return 'ambiguous'
