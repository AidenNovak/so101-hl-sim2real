# [INPUT] real_eval.jsonl、冻结提交与十段双视角原片
# [OUTPUT] 经解码检查的 H.264 总览
# [POS] 真机评测后处理，独立于策略和串口
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
import hashlib
import json
import re
import subprocess
import tempfile
from contextlib import contextmanager
from pathlib import Path

import cv2

OUTPUT = Path("videos/real_10trials_x.mp4")
FPS = 24
MAX_BYTES = 35_000_000


def trials(log):
    rows = [json.loads(line) for line in log]
    rows = [r for r in rows if r["trial"] != "reset"]
    if [r["trial"] for r in rows] != [f"trial_{i}" for i in range(1, 11)]:
        raise ValueError("需要连续的十轮评测")
    commit = rows[0]["commit"]
    if not re.fullmatch(r"[a-f0-9]{40}", commit):
        raise ValueError("缺少完整提交哈希")
    policy = subprocess.check_output(["git", "show", f"{commit}:policy.py"])
    digest = hashlib.sha256(policy).hexdigest()
    for i, row in enumerate(rows, 1):
        if row["commit"] != commit or row["policy_sha256"] != digest:
            raise ValueError(f"第 {i} 轮版本不符")
        if type(row["passed"]) is not bool:
            raise ValueError(f"第 {i} 轮缺少判定")
        path = Path(f"videos/real_trial_{i:02}.mp4")
        if row["video"] != str(path):
            raise ValueError(f"第 {i} 轮路径不符")
        result = "PASS" if row["passed"] else "FAIL"
        yield path, f"Trial {i}/10 | commit {commit[:7]} | {result}"


@contextmanager
def video(path):
    cap = cv2.VideoCapture(str(path))
    try:
        if not cap.isOpened():
            raise OSError(path)
        yield cap
    finally:
        cap.release()


def encode(clips, path, width):
    size = (width, width * 9 // 32)
    out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"avc1"), FPS, size)
    if not out.isOpened():
        raise OSError(path)
    count = 0
    try:
        for source, label in clips:
            with video(source) as cap:
                fps = cap.get(cv2.CAP_PROP_FPS)
                n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
                if not 1 <= fps <= 120 or n <= 0:
                    raise ValueError(source)
                # 逐帧解码，4 倍速重采样，失败片段也完整纳入。
                k = 0
                for j in range(n):
                    ok, frame = cap.read()
                    if not ok or frame.shape[1] * 9 != frame.shape[0] * 32:
                        raise ValueError((source, j))
                    if k * 4 * fps >= (j + 1) * FPS:
                        continue
                    frame = cv2.resize(frame, size, interpolation=cv2.INTER_AREA)
                    font = cv2.FONT_HERSHEY_SIMPLEX
                    scale = width / 1750
                    for color, thickness in [((0, 0, 0), 5), ((255, 255, 255), 2)]:
                        cv2.putText(
                            frame,
                            label,
                            (10, 30),
                            font,
                            scale,
                            color,
                            thickness,
                            cv2.LINE_AA,
                        )
                    while k * 4 * fps < (j + 1) * FPS:
                        out.write(frame)
                        k += 1
                if cap.read()[0]:
                    raise ValueError(f"原片帧数不符 {source}")
                count += k
    finally:
        out.release()
    if count > FPS * 120:
        raise ValueError("4 倍速仍超两分钟，未截断原片")
    with video(path) as cap:
        if (
            cap.get(cv2.CAP_PROP_FOURCC) != cv2.VideoWriter_fourcc(*"h264")
            or cap.get(cv2.CAP_PROP_CODEC_PIXEL_FORMAT)
            != cv2.VideoWriter_fourcc(*"I420")
            or cap.get(cv2.CAP_PROP_FPS) != FPS
        ):
            raise ValueError("需要 H.264 yuv420p 24 fps")
        if not all(cap.read()[0] for _ in range(count)) or cap.read()[0]:
            raise ValueError("总览帧数不符")
    return count


def main():
    with open("real_eval.jsonl") as log:
        clips = list(trials(log))
    hashes = set()
    for source, _ in clips:
        with source.open("rb") as f:
            hashes.add(hashlib.file_digest(f, "sha256").digest())
    if len(hashes) != 10:
        raise ValueError("存在重复原片")
    if OUTPUT.exists():
        raise FileExistsError(OUTPUT)
    with tempfile.TemporaryDirectory(dir=OUTPUT.parent) as tmp:
        path = Path(tmp) / OUTPUT.name
        for width in (1280, 960, 768):
            count = encode(clips, path, width)
            if path.stat().st_size < MAX_BYTES:
                OUTPUT.hardlink_to(path)
                print(OUTPUT, count / FPS, "s", path.stat().st_size, "bytes")
                return
        raise ValueError("总览仍超过体积上限")


if __name__ == "__main__":
    main()
