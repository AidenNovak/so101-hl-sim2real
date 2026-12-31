"""Safe Feetech STS3215 driver and CamCapture interface for real SO-ARM101."""

import fcntl
import json
import os
import select
import struct
import termios
import time
import tty
from pathlib import Path
from urllib.request import urlopen

import cv2
import numpy as np

DEVICE = "/dev/cu.usbmodem5C931309671"
BAUD = 1000000
CAM_URL = "http://127.0.0.1:19480/"
# Verified safe upright pose (after homing_readback.json centering) and safe desk rest pose
UPRIGHT_TICKS = np.array([2048, 2048, 2048, 2048, 2048, 2048], dtype=float)
REST_TICKS = np.array([2048, 2820, 1850, 1920, 2048, 2048], dtype=float)


class ServoBus:
    def __init__(self, device=DEVICE, baud=BAUD, stop_c=63):
        self.device = device
        self.baud = baud
        self.stop_c = stop_c
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.ioctl(self.fd, termios.TIOCEXCL)
        tty.setraw(self.fd)
        try:
            fcntl.ioctl(self.fd, 0x80085402, struct.pack("<Q", baud))
        except OSError:
            fcntl.ioctl(self.fd, 0x80045402, struct.pack("<I", baud))
        time.sleep(0.05)

    def close(self):
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _xfer(self, sid, inst, params, expect_data=0, timeout=0.08):
        body = bytes([sid, len(params) + 2, inst]) + bytes(params)
        pkt = b"\xff\xff" + body + bytes([~sum(body) & 0xFF])
        termios.tcflush(self.fd, termios.TCIFLUSH)
        os.write(self.fd, pkt)
        want = 6 + expect_data
        buf = bytearray()
        end = time.monotonic() + timeout
        while len(buf) < want:
            rem = end - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"ID{sid} inst={inst} got={buf.hex()}")
            r, _, _ = select.select([self.fd], [], [], min(rem, 0.02))
            if r:
                try:
                    chunk = os.read(self.fd, want - len(buf))
                    if chunk:
                        buf.extend(chunk)
                except BlockingIOError:
                    pass
        if buf[0] != 0xFF or buf[1] != 0xFF or buf[2] != sid:
            raise OSError(f"Bad header ID{sid}: {buf.hex()}")
        if (sum(buf[2:]) & 0xFF) != 0xFF:
            raise OSError(f"Bad checksum ID{sid}: {buf.hex()}")
        return buf[4], bytes(buf[5:-1])

    def read_reg(self, sid, addr, size):
        return self._xfer(sid, 2, [addr, size], expect_data=size)

    def write_reg(self, sid, addr, data):
        return self._xfer(sid, 3, [addr, *data], expect_data=0)

    def read_axis(self, sid):
        err, d = self.read_reg(sid, 40, 31)  # reg 40..70
        w = lambda a: int.from_bytes(d[a - 40 : a - 38], "little")
        load_raw = w(60)
        load = -(load_raw & 0x3FF) if (load_raw & 0x400) else (load_raw & 0x3FF)
        return {
            "id": sid,
            "error": err,
            "torque": d[0],
            "acc": d[1],
            "goal": w(42),
            "speed": w(46),
            "limit": w(48),
            "ticks": w(56),
            "load": load,
            "volts": d[22] / 10.0,
            "temp": d[23],
            "status": d[25],
            "current": w(69) & 0x7FFF,
        }

    def telemetry(self):
        return [self.read_axis(i) for i in range(1, 7)]

    def ticks(self):
        return np.array([self.read_axis(i)["ticks"] for i in range(1, 7)], dtype=float)

    def set_limits(self, acc=18, speed=200, limit=800):
        for sid in range(1, 7):
            self.write_reg(sid, 41, [acc])
            self.write_reg(sid, 46, list(int(speed).to_bytes(2, "little")))
            self.write_reg(sid, 48, list(int(limit).to_bytes(2, "little")))

    def enable_inplace(self, acc=18, speed=200, limit=800):
        """Enable torque cleanly in-place with zero jump (pre-set limits, then Goal=Present)."""
        rows = self.telemetry()
        for r in rows:
            if r["temp"] >= self.stop_c:
                raise RuntimeError(f"Overtemp before enable: ID{r['id']}={r['temp']}C")
        self.set_limits(acc=acc, speed=speed, limit=limit)
        for r in rows:
            t = int(np.clip(r["ticks"], 300, 3800))
            self.write_reg(r["id"], 42, list(t.to_bytes(2, "little")))
        time.sleep(0.05)
        return np.array([r["ticks"] for r in rows], dtype=float)

    def disable_all(self):
        for sid in range(1, 7):
            try:
                self.write_reg(sid, 40, [0])
            except Exception:
                pass

    def write_goals(self, target_ticks):
        for sid, val in enumerate(target_ticks, start=1):
            t = int(np.clip(round(float(val)), 300, 3800))
            self.write_reg(sid, 42, list(t.to_bytes(2, "little")))

    def move_smooth(self, target_ticks, duration=1.5, hz=40, speed=420, limit=850, check_every=10):
        """Smooth cubic interpolation with thermal safety (never drops torque in mid-air)."""
        target_ticks = np.asarray(target_ticks, dtype=float)
        start = self.ticks()
        # Automatically lengthen duration if needed so joint speed never saturates firmware limit
        max_delta = float(np.max(np.abs(target_ticks - start)))
        min_dur = max_delta / max(speed * 0.72, 100.0)
        duration = max(float(duration), min_dur)
        self.set_limits(acc=24, speed=speed, limit=limit)
        steps = max(2, int(round(duration * hz)))
        t0 = time.monotonic()
        for i in range(1, steps + 1):
            u = i / steps
            s = u * u * (3.0 - 2.0 * u)
            cmd = start + (target_ticks - start) * s
            self.write_goals(cmd)
            if i % check_every == 0:
                rows = self.telemetry()
                for r in rows:
                    if r["temp"] >= self.stop_c:
                        # Confirm with a second read to ignore single-packet bus glitches
                        r2 = self.read_axis(r["id"])
                        if r2["temp"] >= self.stop_c:
                            raise RuntimeError(f"Overtemp ID{r['id']}={r2['temp']}C")
            sleep_for = t0 + i / hz - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
        time.sleep(0.25)
        return self.telemetry()

    def safe_rest(self):
        """Always lower smoothly onto desk rest posture BEFORE disabling torque."""
        try:
            self.move_smooth(REST_TICKS, duration=2.5, speed=260, limit=750)
            time.sleep(0.3)
        finally:
            self.disable_all()


def fetch_frame(slot):
    with urlopen(CAM_URL + f"{slot}/snapshot.jpg", timeout=2.0) as resp:
        arr = np.frombuffer(resp.read(), np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        raise RuntimeError(f"Failed to decode {slot}")
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def fetch_dual():
    return fetch_frame("ugreen"), fetch_frame("iphone")


def save_snap(name):
    f, t = fetch_dual()
    both = np.hstack([cv2.resize(f, (640, 360)), cv2.resize(t, (640, 360))])
    out = Path(name)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), cv2.cvtColor(both, cv2.COLOR_RGB2BGR))
    return f, t
