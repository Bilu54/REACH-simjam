"""REACH shelf vision: find a grocery item by colour in an RGB-D frame.

Pure Python + numpy/opencv. No Viam imports in the core, so it can be unit
tested offline and called from the simjam-test module's run_task.

Conventions
- Camera frame: Viam / OpenCV pinhole, +X right, +Y down, +Z forward, in mm.
- cam_pose: 4x4 homogeneous transform camera -> world, translation in mm.
- depth: HxW array of millimetres, 0 where nothing is in view.
- Returned positions are world-frame millimetres.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping, Optional, Sequence, Tuple, Union

import cv2
import numpy as np


@dataclass
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    ppx: float
    ppy: float

    @classmethod
    def from_any(cls, obj) -> "Intrinsics":
        """Accept an Intrinsics, a dict, or Viam's IntrinsicParameters."""
        if isinstance(obj, Intrinsics):
            return obj
        get = obj.get if isinstance(obj, Mapping) else lambda k: getattr(obj, k)
        names = {
            "width": ("width", "width_px"),
            "height": ("height", "height_px"),
            "fx": ("fx", "focal_x_px"),
            "fy": ("fy", "focal_y_px"),
            "ppx": ("ppx", "center_x_px"),
            "ppy": ("ppy", "center_y_px"),
        }
        vals = {}
        for field, keys in names.items():
            for k in keys:
                try:
                    v = get(k)
                except AttributeError:
                    v = None
                if v is not None:
                    vals[field] = v
                    break
            else:
                raise ValueError(f"intrinsics missing {field}")
        return cls(int(vals["width"]), int(vals["height"]), float(vals["fx"]),
                   float(vals["fy"]), float(vals["ppx"]), float(vals["ppy"]))

    def scaled_to(self, width: int, height: int) -> "Intrinsics":
        sx, sy = width / self.width, height / self.height
        return Intrinsics(width, height, self.fx * sx, self.fy * sy,
                          self.ppx * sx, self.ppy * sy)


def look_at_pose(position_mm: Sequence[float], target_mm: Sequence[float],
                 world_up: Sequence[float] = (0.0, 0.0, 1.0)) -> np.ndarray:
    """Camera->world 4x4 for a camera at position looking at target.

    Camera axes follow Viam's convention (+Z forward, +Y down).
    """
    p = np.asarray(position_mm, float)
    z = np.asarray(target_mm, float) - p
    z /= np.linalg.norm(z)
    x = np.cross(z, np.asarray(world_up, float))
    if np.linalg.norm(x) < 1e-9:  # looking straight up or down
        x = np.cross(z, np.array([1.0, 0.0, 0.0]))
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, p
    return T


def color_mask(rgb: np.ndarray, target_rgb: Sequence[float], hue_tol: int = 6,
               sat_frac: float = 0.6, min_val: int = 30) -> np.ndarray:
    """Binary mask of pixels whose hue is near target_rgb's hue.

    target_rgb is 0-1 (as in sim-world's props config) or 0-255.
    Saturation must be at least sat_frac of the target's, which keeps the
    low-saturation wooden shelves out of the orange mask.
    """
    t = np.asarray(target_rgb, float)
    if t.max() <= 1.0:
        t = t * 255.0
    t_hsv = cv2.cvtColor(np.uint8([[t]]), cv2.COLOR_RGB2HSV)[0, 0].astype(int)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h = hsv[..., 0].astype(int)
    dh = np.abs(h - t_hsv[0])
    dh = np.minimum(dh, 180 - dh)  # hue wraps (red sits at 0/180)
    mask = (dh <= hue_tol) & (hsv[..., 1] >= sat_frac * t_hsv[1]) & (hsv[..., 2] >= min_val)
    mask = mask.astype(np.uint8)
    k = np.ones((3, 3), np.uint8)
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)


def largest_blob(mask: np.ndarray, min_area: int = 30) -> Optional[np.ndarray]:
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        return None
    idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    if stats[idx, cv2.CC_STAT_AREA] < min_area:
        return None
    return labels == idx


def find_item(rgb: np.ndarray, depth: np.ndarray, intrinsics,
              cam_pose: np.ndarray, target_rgb: Sequence[float], *,
              depth_offset_mm: float = 0.0, half_height_mm: float = 0.0,
              hue_tol: int = 6,
              sat_frac: float = 0.6, min_area: int = 30,
              depth_gate_mm: float = 80.0,
              world_x_min_mm: Optional[float] = None,
              world_y_abs_max_mm: Optional[float] = None
              ) -> Optional[Tuple[float, float, float]]:
    """Return the item's centre (x, y, z) in world mm, or None if not seen.

    1. HSV-threshold around target_rgb, keep the largest blob.
    2. Median depth over the blob, deprojected through the blob's median
       pixel, gives the visible front surface.
    3. depth_offset_mm pushes that point back along the horizontal viewing
       direction to the item's centre (about 0.87 x radius for a cylinder,
       half the thickness for a box seen face-on).
    4. z: with half_height_mm (from the prop's size), the blob's top edge in
       the world minus half the height. The top edge stays visible, while the
       bottom can hide behind a shelf's front lip. Without it, the middle of
       the blob's visible vertical extent.

    world_x_min_mm: if set, colour pixels whose 3D point lies at world x below
    this are ignored before the blob is chosen. REACH uses it to keep the
    robot itself (the SO-101 is yellow, within the spice jar's hue band) and
    the handover table out of the search: only the shelf region counts.
    world_y_abs_max_mm: likewise drop colour pixels with |world y| above this
    (REACH: the pick zone is |y| <= 200 mm; supermarket decor sits outside it).
    """
    intr = Intrinsics.from_any(intrinsics)
    rgb = np.asarray(rgb)
    depth = np.asarray(depth)
    H, W = rgb.shape[:2]
    if depth.shape[:2] != (H, W):
        depth = cv2.resize(depth, (W, H), interpolation=cv2.INTER_NEAREST)
    if (intr.width, intr.height) != (W, H):
        intr = intr.scaled_to(W, H)

    mask = color_mask(rgb, target_rgb, hue_tol, sat_frac)
    if world_x_min_mm is not None or world_y_abs_max_mm is not None:
        mv, mu = np.nonzero(mask)
        md = depth[mv, mu].astype(float)
        pts = cam_pose @ np.stack([(mu - intr.ppx) / intr.fx * md, (mv - intr.ppy) / intr.fy * md,
                                   md, np.ones_like(md)])
        drop = md <= 0
        if world_x_min_mm is not None:
            drop |= pts[0] < world_x_min_mm
        if world_y_abs_max_mm is not None:
            drop |= np.abs(pts[1]) > world_y_abs_max_mm
        mask[mv[drop], mu[drop]] = 0
    blob = largest_blob(mask, min_area)
    if blob is None:
        return None
    blob &= depth > 0
    if blob.sum() < min_area:
        return None

    vs, us = np.nonzero(blob)
    d = depth[vs, us].astype(float)
    # Edge pixels can carry the depth of whatever is behind the item (a shelf's
    # back panel): keep only pixels within depth_gate_mm of the blob's median.
    keep = np.abs(d - np.median(d)) <= depth_gate_mm
    if keep.sum() < min_area:
        return None
    vs, us, d = vs[keep], us[keep], d[keep]
    # Every blob pixel as a 3D point in the camera frame, then the world.
    pts_c = np.stack([(us - intr.ppx) / intr.fx * d,
                      (vs - intr.ppy) / intr.fy * d,
                      d, np.ones_like(d)])
    pts_w = (cam_pose @ pts_c)[:3]

    # Front surface point: median depth through the median pixel.
    dm = float(np.median(d))
    um, vm = float(np.median(us)), float(np.median(vs))
    p_c = np.array([(um - intr.ppx) / intr.fx * dm, (vm - intr.ppy) / intr.fy * dm, dm, 1.0])
    p_w = (cam_pose @ p_c)[:3]

    if depth_offset_mm:
        ray = p_w - cam_pose[:3, 3]
        ray[2] = 0.0  # push horizontally: items stand upright on shelves
        n = np.linalg.norm(ray)
        if n > 1e-6:
            p_w = p_w + ray / n * depth_offset_mm

    z_lo, z_hi = np.percentile(pts_w[2], [2, 98])
    z = z_hi - half_height_mm if half_height_mm else (z_lo + z_hi) / 2
    return (float(p_w[0]), float(p_w[1]), float(z))


def prop_info(world_attributes: Mapping, name: str) -> dict:
    """Colour and centre offset for a prop, looked up by name in sim-world's config.

    Returns {"color": [r, g, b] 0-1, "depth_offset_mm": float,
    "half_height_mm": float}. Pass the last two straight to find_item.
    """
    for p in world_attributes.get("props", []):
        if p.get("name") == name:
            size = float(p.get("size", 0.05)) * 1000.0
            scale = list(p.get("scale", [1, 1, 1]))
            kind = p.get("type", "cube")
            if kind in ("cylinder", "capsule"):
                offset = 0.87 * size * scale[0] / 2
            elif kind == "sphere":
                offset = 0.87 * size / 2
            else:  # cube: assume a face roughly toward the camera (+x)
                offset = size * scale[0] / 2
            half_h = size * (scale[2] if kind != "sphere" else 1) / 2
            return {"color": p.get("color", [0.7, 0.7, 0.7]),
                    "depth_offset_mm": offset, "half_height_mm": half_h}
    raise KeyError(f"no prop named {name!r} in sim-world")
