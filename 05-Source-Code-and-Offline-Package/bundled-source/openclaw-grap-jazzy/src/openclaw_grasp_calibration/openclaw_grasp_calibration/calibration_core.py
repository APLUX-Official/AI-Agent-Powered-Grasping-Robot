"""Deterministic, side-effect-free camera/robot calibration algorithms."""

from dataclasses import dataclass
from itertools import combinations

import numpy as np


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


@dataclass(frozen=True)
class TipSelection:
    pixel: tuple[int, int]
    point_camera: np.ndarray
    depth_median_m: float
    valid_count: int

    def __post_init__(self):
        object.__setattr__(self, "point_camera", _read_only(self.point_camera))


@dataclass(frozen=True)
class CalibrationFit:
    transform: np.ndarray
    residuals_m: np.ndarray
    inlier_mask: np.ndarray

    def __post_init__(self):
        object.__setattr__(self, "transform", _read_only(self.transform))
        object.__setattr__(self, "residuals_m", _read_only(self.residuals_m))
        object.__setattr__(self, "inlier_mask", _read_only(self.inlier_mask))


@dataclass(frozen=True)
class ValidationReport:
    errors_m: np.ndarray
    mean_error_m: float
    max_error_m: float
    max_abs_z_error_m: float
    passed: bool

    def __post_init__(self):
        object.__setattr__(self, "errors_m", _read_only(self.errors_m))


def _read_only(value):
    result = np.array(value, copy=True)
    result.flags.writeable = False
    return result


def _points(value, name, allow_empty=False):
    points = np.asarray(value, dtype=float)
    if points.ndim != 2 or points.shape[1:] != (3,):
        raise ValueError(f"{name} must have shape (N, 3)")
    if not allow_empty and len(points) == 0:
        raise ValueError(f"{name} must not be empty")
    if not np.isfinite(points).all():
        raise ValueError(f"{name} must contain finite values")
    return points


def select_tip_point(
    depth_m, u, v, intrinsics, window_radius=4, depth_tolerance_m=0.030,
    min_cluster_support=3,
):
    """Select the nearest-depth pixel in the valid component containing a click."""
    depth = np.asarray(depth_m, dtype=float)
    if depth.ndim != 2:
        raise ValueError("depth image must be two-dimensional")
    u, v = int(u), int(v)
    if not (0 <= v < depth.shape[0] and 0 <= u < depth.shape[1]):
        raise ValueError("selected pixel is outside the depth image")
    positive = np.isfinite(depth) & (depth > 0)
    if intrinsics.fx <= 0 or intrinsics.fy <= 0:
        raise ValueError("focal lengths must be positive")
    if window_radius < 0 or int(window_radius) != window_radius:
        raise ValueError("window_radius must be a non-negative integer")
    if not np.isfinite(depth_tolerance_m) or depth_tolerance_m < 0:
        raise ValueError("depth_tolerance_m must be non-negative")

    window_radius = int(window_radius)
    yy, xx = np.indices(depth.shape)
    local = (np.abs(xx - u) <= window_radius) & (np.abs(yy - v) <= window_radius)
    candidates = np.argwhere(positive & local)
    if len(candidates) == 0:
        raise ValueError("selected neighborhood has no valid depth")
    component = None
    ordered = sorted(candidates, key=lambda p: ((int(p[1])-u)**2+(int(p[0])-v)**2, int(p[0]), int(p[1])))
    for sy, sx in ordered:
        seed_depth = depth[sy, sx]
        valid = positive & local & (np.abs(depth - seed_depth) <= depth_tolerance_m)
        found, pending, visited = [], [(int(sx), int(sy))], {(int(sx), int(sy))}
        while pending:
            x, y = pending.pop(); found.append((x, y))
            for nx, ny in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if (nx,ny) not in visited and 0 <= ny < depth.shape[0] and 0 <= nx < depth.shape[1] and valid[ny,nx]:
                    visited.add((nx,ny)); pending.append((nx,ny))
        if len(found) >= min_cluster_support:
            component = found; break
    if component is None:
        raise ValueError("no local depth cluster has sufficient support")

    median_depth = float(np.median([depth[y, x] for x, y in component]))
    x, y = min(component, key=lambda p: (abs(depth[p[1], p[0]]-median_depth), (p[0]-u)**2+(p[1]-v)**2, p[1], p[0]))
    z = float(depth[y, x])
    point = np.array(
        [(x - intrinsics.cx) * z / intrinsics.fx,
         (y - intrinsics.cy) * z / intrinsics.fy,
         z],
        dtype=float,
    )
    return TipSelection((x, y), point, median_depth, len(component))


# Fixed 8-table + 4-elevated policy. One bad point per role is tolerated, but
# losing 3/12 or collapsing the intended 3-D workspace is never silent.
MIN_TOTAL_INLIERS = 10
MIN_TABLE_INLIERS = 7
MIN_ELEVATED_INLIERS = 3
MIN_TABLE_X_SPAN_M = 0.15
MIN_TABLE_Y_SPAN_M = 0.10
MIN_TABLE_SECOND_SINGULAR_M = 0.05
MIN_HEIGHT_SEPARATION_M = 0.06


def enforce_fit_coverage(robot_points, roles, inlier_mask):
    points = _points(robot_points, "robot_points")
    roles = np.asarray(roles)
    mask = np.asarray(inlier_mask, dtype=bool)
    if len(points) != 12 or roles.shape != (12,) or mask.shape != (12,):
        raise ValueError("coverage policy requires exactly 8 table and 4 elevated samples")
    table = mask & (roles == "table"); elevated = mask & (roles == "elevated")
    if mask.sum() < MIN_TOTAL_INLIERS or table.sum() < MIN_TABLE_INLIERS or elevated.sum() < MIN_ELEVATED_INLIERS:
        raise ValueError("insufficient inlier coverage for table/elevated roles")
    xy = points[table, :2]
    spans = np.ptp(xy, axis=0)
    singular = np.linalg.svd(xy-xy.mean(axis=0), compute_uv=False)
    if spans[0] < MIN_TABLE_X_SPAN_M or spans[1] < MIN_TABLE_Y_SPAN_M or singular[1] < MIN_TABLE_SECOND_SINGULAR_M:
        raise ValueError("table XY span is insufficient or collinear")
    separation = np.median(points[elevated, 2]) - np.median(points[table, 2])
    if separation < MIN_HEIGHT_SEPARATION_M:
        raise ValueError("elevated/table height separation is insufficient")


def _rigid_transform(camera_points, robot_points):
    camera_center = camera_points.mean(axis=0)
    robot_center = robot_points.mean(axis=0)
    covariance = (camera_points - camera_center).T @ (robot_points - robot_center)
    left, _, right_t = np.linalg.svd(covariance)
    rotation = right_t.T @ left.T
    if np.linalg.det(rotation) < 0:
        right_t[-1] *= -1
        rotation = right_t.T @ left.T
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = robot_center - rotation @ camera_center
    return transform


def _non_collinear(points):
    centered = points - points.mean(axis=0)
    return np.linalg.matrix_rank(centered, tol=1e-10) >= 2


def fit_rigid_transform(camera_points, robot_points, threshold_m=0.020):
    """Fit a rigid transform using deterministic fixed-threshold RANSAC."""
    camera = _points(camera_points, "camera_points")
    robot = _points(robot_points, "robot_points")
    if camera.shape != robot.shape:
        raise ValueError("camera_points and robot_points must have matching shapes")
    if len(camera) < 3:
        raise ValueError("at least three correspondences are required")
    if not _non_collinear(camera) or not _non_collinear(robot):
        raise ValueError("degenerate correspondences")
    if not np.isfinite(threshold_m) or threshold_m <= 0:
        raise ValueError("threshold_m must be positive")

    best = None
    for sample in combinations(range(len(camera)), 3):
        indices = np.asarray(sample)
        if not _non_collinear(camera[indices]) or not _non_collinear(robot[indices]):
            continue
        candidate = _rigid_transform(camera[indices], robot[indices])
        predicted = (candidate[:3, :3] @ camera.T).T + candidate[:3, 3]
        residuals = np.linalg.norm(predicted - robot, axis=1)
        inliers = residuals <= threshold_m
        score = (int(inliers.sum()), -float(residuals[inliers].sum()))
        if best is None or score > best[0]:
            best = (score, inliers)
    if best is None or best[0][0] < 3:
        raise ValueError("degenerate correspondences")

    inliers = best[1]
    seen = set()
    while True:
        key = inliers.tobytes()
        if key in seen:
            raise ValueError("inlier classification did not converge")
        seen.add(key)
        if inliers.sum() < 3:
            raise ValueError("fewer than three inlier correspondences")
        if not _non_collinear(camera[inliers]) or not _non_collinear(robot[inliers]):
            raise ValueError("degenerate inlier correspondences")
        transform = _rigid_transform(camera[inliers], robot[inliers])
        predicted = (transform[:3, :3] @ camera.T).T + transform[:3, 3]
        residuals = np.linalg.norm(predicted - robot, axis=1)
        updated_inliers = residuals <= threshold_m
        if np.array_equal(updated_inliers, inliers):
            break
        inliers = updated_inliers
    return CalibrationFit(transform, residuals, inliers)


def validate_transform(transform, camera_points, robot_points):
    transform = np.asarray(transform, dtype=float)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError("transform must be a finite 4x4 matrix")
    camera = _points(camera_points, "camera_points")
    robot = _points(robot_points, "robot_points")
    if camera.shape != robot.shape:
        raise ValueError("camera_points and robot_points must have matching shapes")
    predicted = (transform[:3, :3] @ camera.T).T + transform[:3, 3]
    delta = predicted - robot
    errors = np.linalg.norm(delta, axis=1)
    mean_error = float(errors.mean())
    max_error = float(errors.max())
    max_abs_z_error = float(np.abs(delta[:, 2]).max())
    return ValidationReport(
        errors,
        mean_error,
        max_error,
        max_abs_z_error,
        bool(mean_error <= 0.010 and max_error <= 0.020 and max_abs_z_error <= 0.010),
    )


def table_height(robot_table_points):
    points = _points(robot_table_points, "table points")
    return float(np.median(points[:, 2]))
