# [INPUT] 六轴保持和卸力异常实录与只读适配器
# [OUTPUT] 保持漂移、限值与串口解码回归测试
# [POS] 离线验证真机自检，不连接总线
# [PROTOCOL]: 变更时更新此头部，然后检查 AGENTS.md
import json
import unittest
from unittest.mock import patch

from real_env import axis_state, check_hold, check_released


class HoldTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open("videos/probe_1798703106533069000.jsonl") as log:
            cls.trace = [json.loads(line) for line in log]
        cls.hold = [s["axes"] for s in cls.trace if s.get("stage") == "hold"]
        for rows in cls.hold:
            for row in rows:
                row["error"] = row.pop("err")
        cls.targets = [r["ticks"] for r in cls.trace[0]["axes"]]

    def test_first_drift(self):
        for rows in self.hold:
            if abs(rows[3]["ticks"] - self.targets[3]) > 8:
                with self.assertRaisesRegex(RuntimeError, "ID4 保持漂移 -11"):
                    check_hold(rows, self.targets)
                break
            check_hold(rows, self.targets)
        else:
            self.fail("未重放保持异常")
        self.assertTrue(all(r["torque"] == 0 for r in self.trace[-1]["axes"]))

    def test_each_axis(self):
        for i in range(6):
            for key, value in {
                "goal": 2040,
                "ticks": 2060,
                "acc": 0,
                "speed": 0,
                "limit": 1000,
                "current": 150,
                "load": 600,
                "temp": 62,
                "status": 1,
                "error": 1,
                "torque": 0,
                "lock": 0,
                "mode": 1,
                "volts": 0,
            }.items():
                with self.subTest(axis=i + 1, field=key):
                    rows = self.hold[0].copy()
                    rows[i] = {**rows[i], key: value}
                    with self.assertRaises(RuntimeError):
                        check_hold(rows, self.targets)
        with self.assertRaises(ValueError):
            check_hold(self.hold[0][:-1], self.targets)

    def test_registers(self):
        # 地址 31..70，使用独立字节串检查偏移。
        payload = bytes.fromhex(
            "c40e 00 14 c8 50 0a c8 c8 01 0f 0108 0000 a000 8a02 "
            "0000000000 01 6b07 0000 6804 7a 22 00 00 00 6b07 0300"
        )
        with patch("real_env.read", return_value=(0, payload)) as read:
            row = axis_state(9, 4)
            read.assert_called_once_with(9, 4, 31, 40)
        self.assertEqual(
            row,
            {
                "id": 4,
                "error": 0,
                "offset": 3780,
                "mode": 0,
                "torque": 1,
                "acc": 15,
                "goal": 2049,
                "speed": 160,
                "limit": 650,
                "lock": 1,
                "ticks": 1899,
                "load": 104,
                "volts": 12.2,
                "temp": 34,
                "status": 0,
                "current": 3,
            },
        )


class ReleaseTest(unittest.TestCase):
    def test_torque_off_while_falling(self):
        with open("videos/micro_1798703430659777000.jsonl") as log:
            rows = [
                {"time": r["t"], "axes": r["axes"]}
                for r in map(json.loads, log)
                if r.get("stage") in ("off", "end")
            ]
        with self.assertRaisesRegex(RuntimeError, r"ID2 卸力后位移 \+216"):
            check_released(rows)

    def test_stationary_capture(self):
        with open("videos/preflight-1798703455897677000.jsonl") as log:
            samples = [r for r in map(json.loads, log) if "axes" in r]
        check_released(samples)
        for incomplete in [[], samples[:2], samples[::5]]:
            with self.assertRaises(RuntimeError):
                check_released(incomplete)
        samples[2]["axes"][4]["torque"] = 1
        with self.assertRaisesRegex(RuntimeError, "卸力或状态异常"):
            check_released(samples)
