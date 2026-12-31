# [INPUT] 前视与俯视 RGB、六轴弧度、平面标定
# [OUTPUT] 视觉估计和 50 Hz 关节轨迹
# [POS] 两种环境共享的无状态视觉策略
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
import cv2
import numpy as np

from control import PARK, Motion, ik, target


def locate(front, top, c):
    if list(top.shape) != c["shape"] or top.shape != front.shape or front.std() < 10:
        raise ValueError("相机输入异常")
    mask = cv2.inRange(top, (c["threshold"],) * 3, (255,) * 3)
    x, y, r, b = c["roi"]
    contours = cv2.findContours(
        mask[y:b, x:r], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE, offset=(x, y)
    )[0]

    def box(key):
        lo, hi = c[key]
        (contour,) = [a for a in contours if lo < cv2.contourArea(a) < hi]
        pts = cv2.perspectiveTransform(
            contour.astype(np.float32), np.array(c["uv_to_mm"], float)
        )
        center, (w, h), angle = cv2.minAreaRect(pts)
        return np.array(center), np.deg2rad((angle + 90 * (w > h)) % 180 - 180)

    part, yaw = box("part_area")
    pad, _ = box("pad_area")
    return part, yaw, pad


def plan(front, top, q, c):
    home = target(*PARK)
    if not np.allclose(q, np.r_[ik(*home[:4]), home[4]], atol=0.08):
        raise ValueError("起始姿态不符")
    part, a, pad = locate(front, top, c)
    pick = part + 14 * np.array([np.sin(a), -np.cos(a)])
    pad = pad - np.array([0.0, 14.0])
    motion = Motion(home)
    yield from motion.hold("ready", 0.4)
    for stage, xy, z, gap, angle, t in [
        ("approach", pick, 82, 16, a, 2.2),
        ("lower", pick, 34, 16, a, 1.3),
        ("close", pick, 34, -4, a, 0.7),
        ("grip", pick, 34, -4, a, 0.3),
        ("lift", pick, 82, -4, a, 1.4),
        ("transfer", pad, 82, -4, 0, 2.4),
        ("insert", pad, 38, -4, 0, 1.3),
        ("settle", pad, 38, -4, 0, 0.25),
        ("open", pad, 38, 16, 0, 0.6),
        ("retreat", pad, 82, 16, 0, 1.1),
    ]:
        yield from motion.move(stage, target(*xy, z, 23, gap, angle), t)
    yield from motion.hold("done", 0.6)
