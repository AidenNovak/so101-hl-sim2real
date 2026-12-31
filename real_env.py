# [INPUT] STS3215 总线、CamCapture 实时图像、真机配置
# [OUTPUT] 六轴遥测、保持与卸力状态校验、双视角证据
# [POS] 真机标定前的只读适配器
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
import fcntl
import json
import os
import select
import struct
import termios
import time
import tty
from urllib.request import urlopen

import cv2
import numpy as np

with open("calib_real.json") as config:
    C = json.load(config)
URL = "http://127.0.0.1:19480/"


def read(fd, i, start, size):
    packet = bytes([i, 4, 2, start, size])
    termios.tcflush(fd, termios.TCIFLUSH)
    request = b"\xff\xff" + packet + bytes([~sum(packet) & 255])
    if os.write(fd, request) != len(request):
        raise OSError("串口读请求不完整")
    buf = b""
    end = time.monotonic() + 0.15
    while len(buf) < 6 + size:
        if not select.select([fd], [], [], max(0, end - time.monotonic()))[0]:
            raise TimeoutError((i, buf.hex()))
        chunk = os.read(fd, 6 + size - len(buf))
        if not chunk:
            raise OSError("串口断开")
        buf += chunk
    if buf[:4] != bytes([255, 255, i, size + 2]) or sum(buf[2:]) % 256 != 255:
        raise OSError(buf.hex())
    return buf[4], buf[5:-1]


def axis_state(fd, i):
    error, data = read(fd, i, 31, 40)

    def word(address):
        return int.from_bytes(data[address - 31 : address - 29], "little")

    return {
        "id": i,
        "error": error,
        "offset": word(31),
        "mode": data[2],
        "torque": data[9],
        "acc": data[10],
        "goal": word(42),
        "speed": word(46),
        "limit": word(48),
        "lock": data[24],
        "ticks": word(56),
        "load": word(60) & 1023,
        "volts": data[31] / 10,
        "temp": data[32],
        "status": data[34],
        "current": word(69) & 32767,
    }


def check_hold(rows, targets):
    # 等位自检独立于运动行程。对照主机锁存值，以免错误目标掩盖漂移。
    if [r["id"] for r in rows] != list(range(1, 7)) or len(targets) != 6:
        raise ValueError("六轴状态不完整")
    for r, target in zip(rows, targets):
        if (
            r["error"]
            or r["status"]
            or r["mode"]
            or r["lock"] != 1
            or not 10 <= r["temp"] < C["stop_c"]
            or not 11.3 <= r["volts"] <= 12.8
            or r["current"] >= 150
            or r["load"] >= 600
            or (r["torque"], r["acc"], r["speed"], r["limit"]) != (1, 15, 160, 650)
            or not 1200 <= target <= 2900
            or r["goal"] != target
        ):
            raise RuntimeError(("等位自检异常", r))
        if abs(r["ticks"] - target) > 8:
            raise RuntimeError(f"ID{r['id']} 保持漂移 {r['ticks'] - target:+d} ticks")


def check_released(samples):
    # 卸力后的读数只能证明观察窗口内的静止状态，不能证明已有物理支撑。
    baseline = None
    for sample in samples:
        rows = sample["axes"]
        if [r["id"] for r in rows] != list(range(1, 7)):
            raise ValueError("六轴状态不完整")
        if any(r["torque"] or r["error"] or r["status"] for r in rows):
            raise RuntimeError("卸力或状态异常")
        ticks = np.array([r["ticks"] for r in rows])
        if baseline is None:
            baseline = ticks
            start = previous = sample["time"]
            continue
        delta = ticks - baseline
        if np.any(abs(delta) > 8):
            i = int(np.argmax(abs(delta)))
            raise RuntimeError(f"ID{i + 1} 卸力后位移 {delta[i]:+d} ticks")
        if not 0 < sample["time"] - previous <= 0.6:
            raise RuntimeError("采样间断")
        previous = sample["time"]
    if baseline is None or previous - start < 2:
        raise RuntimeError("静止观测不足两秒")


def telemetry():
    fd = os.open(C["device"], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        fcntl.ioctl(fd, 0x80085402, struct.pack("I", C["baud"]))
        time.sleep(0.15)
        return [axis_state(fd, i) for i in range(1, 7)]
    finally:
        os.close(fd)


def fetch(path):
    with urlopen(URL + path, timeout=1) as response:
        return response.read()


def frames(previous=None):
    names = ("ugreen", "iphone")
    deadline = time.monotonic() + 0.4
    while time.monotonic() < deadline:
        status = json.loads(fetch("status"))
        stamps = [status[n]["lastFrameTimestamp"] for n in names]
        if (
            (not previous or all(a > b for a, b in zip(stamps, previous)))
            and max(stamps) - min(stamps) <= 0.25
            and 0 <= time.time() - min(stamps) < 0.5
        ):
            break
        time.sleep(0.02)
    else:
        raise RuntimeError(("双路帧过期或不同步", stamps, time.time()))
    images = []
    for name in names:
        a = cv2.imdecode(
            np.frombuffer(fetch(name + "/snapshot.jpg"), np.uint8), cv2.IMREAD_COLOR
        )
        if a is None or list(a.shape) != C["shape"]:
            raise RuntimeError(name)
        images.append(cv2.cvtColor(a, cv2.COLOR_BGR2RGB))
    if time.time() - min(stamps) > 0.6:
        raise RuntimeError("取帧延迟")
    return images, stamps


def record(seconds):
    base = "videos/preflight-" + str(time.time_ns())
    writer = cv2.VideoWriter(
        base + ".mp4", cv2.VideoWriter_fourcc(*"avc1"), 5, (1280, 360)
    )
    if not writer.isOpened():
        raise OSError(base)
    start = time.monotonic()
    try:
        with open(base + ".jsonl", "x") as log:
            previous = None
            for i in range(seconds * 5):
                time.sleep(max(0, start + i / 5 - time.monotonic()))
                rows = telemetry()
                print(
                    json.dumps({"time": time.time(), "axes": rows}),
                    file=log,
                    flush=True,
                )
                if any(
                    row["temp"] >= C["stop_c"] or row["error"] or row["status"]
                    for row in rows
                ):
                    raise RuntimeError("温度或舵机状态异常")
                images, stamps = frames(previous)
                previous = stamps
                print(
                    json.dumps({"frame": i, "timestamps": stamps}), file=log, flush=True
                )
                writer.write(
                    cv2.cvtColor(
                        cv2.resize(np.hstack(images), (1280, 360)), cv2.COLOR_RGB2BGR
                    )
                )
    finally:
        writer.release()
    with open(base + ".jsonl") as log:
        check_released(row for row in map(json.loads, log) if "axes" in row)
    return base


def preview():
    import policy

    rows = telemetry()
    if any(row["temp"] >= C["stop_c"] or row["error"] or row["status"] for row in rows):
        raise RuntimeError("温度或舵机状态异常")
    missing = [key for key, value in C.items() if value is None]
    if missing:
        raise RuntimeError(("缺少实测标定", missing))
    images, _ = frames()
    ticks = np.array([row["ticks"] for row in rows])
    q = (ticks - C["zero_ticks"]) * C["directions"] * (2 * np.pi / 4096)
    return list(policy.plan(*images, q, C))


if __name__ == "__main__":
    print(json.dumps(telemetry()))
