"""Black-line detection on the D435i colour image -> ground points in the
robot frame (x forward, y left, origin = wheel axle). numpy + OpenCV only.

Rejects: wide dark areas (floor outside the mat, the robot's own shadow,
dark bottles) by a width test against the expected width of a 2 cm line at
that distance; saturated colours (bottles); and, when depth is given,
pixels that are not on the ground plane.
Camera mount from the team's settings (camera_mount_m_deg, camera_info)."""
import math

import numpy as np

try:
    import cv2
except ImportError:  # detection unavailable, correction simply not used
    cv2 = None


class GroundCamera:
    def __init__(self, fx=307.05, fy=307.18, cx=213.91, cy=119.98, w=424, h=240,
                 mount=(0.027, 0.035, 0.235), pitch_deg=14.2, yaw_deg=-0.1107, roll_deg=0.5):
        self.fx, self.fy, self.cx, self.cy, self.w, self.h = fx, fy, cx, cy, w, h
        self.t = np.array(mount, dtype=float)
        p, y, r = (math.radians(v) for v in (pitch_deg, yaw_deg, roll_deg))
        # camera optical frame (x right, y down, z forward) -> robot frame
        base = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
        Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
        Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        self.R = Rz @ Ry @ Rx @ base
        uu, vv = np.meshgrid(np.arange(w), np.arange(h))
        rays = np.stack([(uu - cx) / fx, (vv - cy) / fy, np.ones_like(uu, dtype=float)], -1) @ self.R.T
        with np.errstate(divide="ignore", invalid="ignore"):
            s = -self.t[2] / rays[..., 2]
        s[rays[..., 2] >= -1e-6] = np.nan
        self.gx = self.t[0] + s * rays[..., 0]
        self.gy = self.t[1] + s * rays[..., 1]
        self.range = np.hypot(self.gx - self.t[0], self.gy - self.t[1])
        self.depth_z = s  # distance along the optical axis would need ray z; keep slant length
        self.slant = s * np.linalg.norm(rays, axis=-1)


def detect_line_points(bgr, cam, depth_m=None, near=0.33, far=1.0, line_w=0.02,
                       step=2, max_points=150):
    """Returns an (N, 2) array of ground points (robot frame) on black lines."""
    if cv2 is None:
        return np.zeros((0, 2))
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    V = hsv[..., 2].astype(np.float32)
    S = hsv[..., 1]
    valid = np.isfinite(cam.range) & (cam.range >= near) & (cam.range <= far)
    rows = np.where(valid.any(axis=1))[0]
    if rows.size == 0:
        return np.zeros((0, 2))
    white = np.percentile(V[valid], 80) if valid.any() else 200.0
    dark = (V < 0.55 * white) & (S < 90) & valid
    pts = []
    exp_px = cam.fx * line_w / np.maximum(cam.range, 1e-3)
    # horizontal runs
    for r in rows[::step]:
        row = dark[r]
        if not row.any():
            continue
        d = np.diff(np.concatenate([[0], row.astype(np.int8), [0]]))
        starts, ends = np.where(d == 1)[0], np.where(d == -1)[0]
        for a, b in zip(starts, ends):
            c = (a + b - 1) // 2
            e = exp_px[r, c]
            if 0.4 * e <= (b - a) <= 3.0 * e + 1:
                # must be bright on both sides (a thin line on the white mat)
                if a >= 2 and b + 2 < cam.w and V[r, a - 2] > 0.75 * white and V[r, b + 1] > 0.75 * white:
                    pts.append((r, c))
    # vertical runs (lines running across the image)
    cols = np.arange(0, cam.w, step)
    for c in cols:
        col = dark[:, c]
        if not col.any():
            continue
        d = np.diff(np.concatenate([[0], col.astype(np.int8), [0]]))
        starts, ends = np.where(d == 1)[0], np.where(d == -1)[0]
        for a, b in zip(starts, ends):
            r = (a + b - 1) // 2
            e = exp_px[r, c] * cam.fy / cam.fx
            if 0.4 * e <= (b - a) <= 3.0 * e + 1:
                if a >= 2 and b + 1 < cam.h and V[a - 2, c] > 0.75 * white and V[b + 1, c] > 0.75 * white:
                    pts.append((r, c))
    if not pts:
        return np.zeros((0, 2))
    P = np.array(pts)
    if depth_m is not None:
        dz = depth_m[P[:, 0], P[:, 1]]
        ok = (dz <= 0) | (np.abs(dz - cam.slant[P[:, 0], P[:, 1]]) < 0.15 * cam.slant[P[:, 0], P[:, 1]])
        P = P[ok]
    if len(P) > max_points:
        P = P[np.linspace(0, len(P) - 1, max_points).astype(int)]
    return np.stack([cam.gx[P[:, 0], P[:, 1]], cam.gy[P[:, 0], P[:, 1]]], -1)


def apply_bias(P, bias):
    """Correct camera-mount error: rotate by dyaw then shift (robot frame)."""
    if len(P) == 0:
        return P
    dx, dy, dth = bias
    c, s = math.cos(dth), math.sin(dth)
    return np.stack([c * P[:, 0] - s * P[:, 1] + dx, s * P[:, 0] + c * P[:, 1] + dy], -1)


def fit_bias(frames, pose, field):
    """frames: list of (N,2) point arrays taken with the robot standing still
    at a precisely placed, known pose. Returns (dx, dy, dyaw) that best lays
    the detected lines onto the map lines, and the mean residual (m).
    Place the robot so it sees two non-parallel lines (e.g. a wall end and
    the outer frame), otherwise one direction stays unobservable."""
    pts = [p for p in frames if len(p)]
    if not pts:
        return (0.0, 0.0, 0.0), None
    P = np.vstack(pts)
    if len(P) > 600:
        P = P[np.linspace(0, len(P) - 1, 600).astype(int)]
    x, y, yaw = pose

    def cost(b):
        Q = apply_bias(P, b)
        c, s = math.cos(yaw), math.sin(yaw)
        return float(np.mean([min(field.nearest_line_point(x + c * px - s * py, y + s * px + c * py,
                                                           diamonds=False)[2], 0.12)
                              for px, py in Q]))
    best = (cost((0, 0, 0)), (0.0, 0.0, 0.0))
    for dth in np.radians(np.arange(-5, 5.01, 1.0)):
        for dy in np.arange(-0.08, 0.081, 0.02):
            for dx in (-0.06, -0.03, 0.0, 0.03, 0.06):
                c_ = cost((dx, dy, dth))
                if c_ < best[0]:
                    best = (c_, (dx, dy, dth))
    b0 = best[1]
    for dth in b0[2] + np.radians(np.arange(-1, 1.01, 0.25)):
        for dy in b0[1] + np.arange(-0.02, 0.021, 0.005):
            for dx in b0[0] + np.arange(-0.03, 0.031, 0.01):
                c_ = cost((dx, dy, dth))
                if c_ < best[0]:
                    best = (c_, (float(dx), float(dy), float(dth)))
    return best[1], best[0]
