"""Synthetic camera frames for the mock drone (blueprint 7.2).

Draws a textured target (a standing person-sized board) on a textured background, as seen by a pinhole
camera with the drone camera's 62 by 48 degree field of view. The camera looks along body +x (forward),
image right is body +y, image down is body +z (FRD, 4.1). The world frame is NED with z down.

Imported by mock_drone.py, so the loop closes: planner setpoint, physics, new frame, tracker.
"""

from __future__ import annotations

import io
import math
from dataclasses import dataclass

from PIL import Image, ImageDraw, ImageFilter

HFOV_DEG = 62.0
VFOV_DEG = 48.0


def quat_rotate_inv(q: tuple[float, float, float, float], v: tuple[float, float, float]) -> tuple[float, float, float]:
    """World to body for a body-to-world quaternion (w, x, y, z)."""
    w, x, y, z = q
    # Rotation matrix R (body to world); its transpose maps world to body.
    r00 = 1 - 2 * (y * y + z * z)
    r01 = 2 * (x * y - w * z)
    r02 = 2 * (x * z + w * y)
    r10 = 2 * (x * y + w * z)
    r11 = 1 - 2 * (x * x + z * z)
    r12 = 2 * (y * z - w * x)
    r20 = 2 * (x * z - w * y)
    r21 = 2 * (y * z + w * x)
    r22 = 1 - 2 * (x * x + y * y)
    vx, vy, vz = v
    return (r00 * vx + r10 * vy + r20 * vz, r01 * vx + r11 * vy + r21 * vz, r02 * vx + r12 * vy + r22 * vz)


@dataclass
class Target:
    north_m: float = 3.0
    east_m: float = 0.0
    width_m: float = 0.5
    height_m: float = 1.7
    visible: bool = True


class SceneRenderer:
    def __init__(self, width: int = 640, height: int = 480, seed: int = 7, zoom: float = 1.0):
        self.width = width
        self.height = height
        # A centred crop of 1/zoom of the field at the same output size is a pinhole camera with zoom times the focal
        # length (I-25).
        self.fx = zoom * (width / 2) / math.tan(math.radians(HFOV_DEG / 2))
        self.fy = zoom * (height / 2) / math.tan(math.radians(VFOV_DEG / 2))
        self._sky = self._texture(width, height, (150, 180, 215), 18, seed)
        self._ground = self._texture(width, height, (95, 120, 80), 40, seed + 1)
        self._target_tex = self._target_texture(seed + 2)

    @staticmethod
    def _texture(w: int, h: int, base: tuple[int, int, int], amp: int, seed: int) -> Image.Image:
        # Deterministic blotches so the tracker has texture to hold on to, without numpy.
        img = Image.new("RGB", (w, h), base)
        d = ImageDraw.Draw(img)
        state = seed * 2654435761 & 0xFFFFFFFF
        for _ in range(400):
            state = (state * 1664525 + 1013904223) & 0xFFFFFFFF
            x = state % w
            state = (state * 1664525 + 1013904223) & 0xFFFFFFFF
            y = state % h
            state = (state * 1664525 + 1013904223) & 0xFFFFFFFF
            r = 4 + state % 18
            delta = (state >> 8) % (2 * amp + 1) - amp
            colour = tuple(max(0, min(255, c + delta)) for c in base)
            d.ellipse([x - r, y - r, x + r, y + r], fill=colour)
        return img.filter(ImageFilter.GaussianBlur(2))

    @staticmethod
    def _target_texture(seed: int) -> Image.Image:
        img = Image.new("RGB", (60, 200), (200, 60, 50))
        d = ImageDraw.Draw(img)
        d.ellipse([15, 0, 45, 30], fill=(230, 190, 160))          # head
        d.rectangle([5, 32, 55, 110], fill=(40, 70, 170))          # torso
        for i in range(6):
            d.line([5, 40 + 12 * i, 55, 34 + 12 * i], fill=(240, 240, 240), width=3)
        d.rectangle([8, 112, 28, 200], fill=(40, 40, 40))           # legs
        d.rectangle([32, 112, 52, 200], fill=(40, 40, 40))
        return img

    def project(self, cam_pos_ned: tuple[float, float, float], q: tuple[float, float, float, float],
                p_world: tuple[float, float, float]) -> tuple[float, float, float] | None:
        rel = (p_world[0] - cam_pos_ned[0], p_world[1] - cam_pos_ned[1], p_world[2] - cam_pos_ned[2])
        bx, by, bz = quat_rotate_inv(q, rel)
        if bx <= 0.05:
            return None
        return (self.width / 2 + self.fx * by / bx, self.height / 2 + self.fy * bz / bx, bx)

    def target_box(self, pos_ned, q, target: Target) -> tuple[float, float, float, float] | None:
        """Bounding box of the target in pixels (x0, y0, x1, y1), or None when it is behind the camera."""
        corners = []
        # Board faces the camera: offset along the world east axis rotated to face the drone.
        dn, de = target.north_m - pos_ned[0], target.east_m - pos_ned[1]
        dist = math.hypot(dn, de) or 1.0
        perp = (-de / dist, dn / dist)
        for side in (-0.5, 0.5):
            for z in (0.0, -target.height_m):
                p = (target.north_m + perp[0] * side * target.width_m, target.east_m + perp[1] * side * target.width_m, z)
                proj = self.project(pos_ned, q, p)
                if proj is None:
                    return None
                corners.append(proj)
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return (min(xs), min(ys), max(xs), max(ys))

    def render(self, pos_ned: tuple[float, float, float], q: tuple[float, float, float, float], target: Target,
               quality: int = 60) -> bytes:
        img = self._ground.copy()
        # Horizon: the image row of a far point straight ahead in the horizontal plane, tilted by roll.
        w, x, y, z = q
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        far = (pos_ned[0] + 1000 * math.cos(yaw), pos_ned[1] + 1000 * math.sin(yaw), pos_ned[2])
        side = (-math.sin(yaw), math.cos(yaw))   # horizontal unit vector to the right of the heading
        left = (far[0] - 500 * side[0], far[1] - 500 * side[1], far[2])
        right = (far[0] + 500 * side[0], far[1] + 500 * side[1], far[2])
        pl, pr = self.project(pos_ned, q, left), self.project(pos_ned, q, right)
        if pl and pr:
            mask = Image.new("L", (self.width, self.height), 0)
            md = ImageDraw.Draw(mask)
            slope = (pr[1] - pl[1]) / (pr[0] - pl[0]) if pr[0] != pl[0] else 0.0
            y_left = pl[1] + slope * (0 - pl[0])
            y_right = pl[1] + slope * (self.width - pl[0])
            md.polygon([(0, -10000), (self.width, -10000), (self.width, y_right), (0, y_left)], fill=255)
            img.paste(self._sky, (0, 0), mask)
        if target.visible:
            box = self.target_box(pos_ned, q, target)
            if box is not None:
                x0, y0, x1, y1 = box
                bw, bh = int(x1 - x0), int(y1 - y0)
                if 2 <= bw <= 4 * self.width and 2 <= bh <= 4 * self.height:
                    sprite = self._target_tex.resize((bw, bh))
                    img.paste(sprite, (int(x0), int(y0)))
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=quality)
        return buf.getvalue()
