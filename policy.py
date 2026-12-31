# [INPUT] 前视与俯视 RGB、六轴弧度、平面标定
# [OUTPUT] 内耳抓放点估计和 50 Hz 关节轨迹
# [POS] 两种环境共享的无状态视觉策略
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
import cv2
import numpy as np

from control import CONTROL_HZ, PARK, Motion, ik, target


# SO-101 MJCF 的六轴控制范围，单位为弧度。
LO = np.array([-1.91986, -1.74533, -1.69, -1.65806, -2.74385, -0.17453])
HI = np.array([1.91986, 1.74533, 1.69, 1.65806, 2.84121, 1.74533])
INNER_Y = 8.5  # 工件局部 Y，单位 mm
GRASP_Z = 36
CLOSE_GAP = -7


def locate(front, top, c):
    if list(top.shape) != c["shape"] or top.shape != front.shape or front.std() < 10:
        raise ValueError("相机输入异常")
    x, y, r, b = c["roi"]
    # 同行桌面亮度跟随反光梯度，闭运算跨过塔身阴影。
    white = top[y:b, x:r].min(axis=2)
    floor = np.median(white, axis=1, keepdims=True) + 18
    mask = (white >= np.maximum(c["threshold"], floor)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (29, 29))
    mask = cv2.morphologyEx(np.pad(mask, 14), cv2.MORPH_CLOSE, kernel)[14:-14, 14:-14]
    contours = cv2.findContours(
        mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE, offset=(x, y)
    )[0]

    def box(key):
        lo, hi = c[key]
        (contour,) = [a for a in contours if lo < cv2.contourArea(a) < hi]
        pts = cv2.perspectiveTransform(
            contour.astype(np.float32), np.array(c["uv_to_mm"], float)
        )
        center, (w, h), angle = cv2.minAreaRect(pts)
        yaw = np.deg2rad((angle + 90 * (w > h)) % 180 - 180)
        return np.array(center), yaw, pts, max(w, h)

    part, yaw, pts, length = box("part_area")
    # 在毫米平面比较两端横宽，避开圆角和中间阴影。窄端为塔。
    u, v = np.sin(yaw), np.cos(yaw)
    local = (pts[:, 0] - part) @ np.array([[u, v], [-v, u]])
    hull = cv2.convexHull(local.astype(np.float32))

    def width(sign):
        band = np.float32([[0.225, -1], [0.425, -1], [0.425, 1], [0.225, 1]])
        band *= sign * length
        _, clipped = cv2.intersectConvexConvex(hull, band)
        return np.ptp(clipped[:, 0, 1])

    if width(1) > width(-1):
        yaw += np.pi
    pad, *_ = box("pad_area")
    return part, yaw, pad


def plan(front, top, q, c):
    home = target(*PARK)
    parked = np.r_[ik(*home[:4]), home[4]]
    if not np.allclose(q, parked, atol=0.08):
        raise ValueError("起始姿态不符")
    part, a, pad = locate(front, top, c)
    pick = part + INNER_Y * np.array([-np.sin(a), np.cos(a)])
    # 两种塔向都转到零偏航，塔端落在垫心的负 Y 侧。
    place = pad + np.array([0.0, INNER_Y])
    # 远端降低腕俯仰，在转运中点向基座收回一成后升高。
    via = 0.9 * (pick + place) / 2
    motion = Motion(home)
    # 从实测姿态连续过渡，整段通过逆解和限位检查后才输出首帧。
    ready = np.linspace(q, parked, round(CONTROL_HZ * 0.4) + 1)[1:]
    path = [("ready", pose) for pose in ready]
    for stage, xy, z, gap, angle, t in [
        ("approach", pick, 68, 22, a, 2.2),
        ("lower", pick, GRASP_Z, 22, a, 1.3),
        ("close", pick, GRASP_Z, CLOSE_GAP, a, 0.7),
        ("grip", pick, GRASP_Z, CLOSE_GAP, a, 0.3),
        ("lift", pick, 68, CLOSE_GAP, a, 1.4),
        ("transfer", via, 87, CLOSE_GAP, a / 2, 1.2),
        ("transfer", place, 68, CLOSE_GAP, 0, 1.2),
        ("insert", place, 38, CLOSE_GAP, 0, 1.3),
        ("settle", place, 38, CLOSE_GAP, 0, 0.25),
        ("open", place, 38, 22, 0, 0.6),
        ("retreat", place, 68, 22, 0, 1.1),
    ]:
        try:
            path.extend(motion.move(stage, target(*xy, z, 23, gap, angle), t))
        except ValueError as exc:
            raise ValueError(f"{stage} 目标不可达") from exc
    path.extend(motion.hold("done", 0.6))
    poses = np.array([pose for _, pose in path])
    if not np.all((LO <= poses) & (poses <= HI)):
        raise ValueError("轨迹超出关节范围")
    yield from path
