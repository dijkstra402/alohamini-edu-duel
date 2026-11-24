"""隔离仿真同一主机上的回合信封和阶段确认。"""

import json
import time
from dataclasses import dataclass

from .arena import ROBOT_IDS
from .peer_sync import LINK_STOP_TIMEOUT

PHASES = ("停车", "准备", "走位", "公开", "拉开")
STATES = ("执行中", "完成", "中断")
LEASE_NS = int(LINK_STOP_TIMEOUT * 1e9)


@dataclass(frozen=True)
class RoundStep:
    serial: int
    number: int
    phase: str

    def encode(self, run_id, **payload):
        return json.dumps({
            "run_id": run_id, "serial": self.serial, "round": self.number,
            "phase": self.phase, "sent_ns": time.monotonic_ns(), **payload,
        }, ensure_ascii=False, allow_nan=False)


def decode(raw, run_id, now_ns):
    try:
        data = json.loads(raw)
        serial, number, phase, sent = (
            data["serial"], data["round"], data["phase"], data["sent_ns"]
        )
        if (
            data["run_id"] == run_id and type(serial) is int and serial > 0
            and type(number) is int and number >= 0 and phase in PHASES
            and type(sent) is int and 0 <= now_ns - sent < LEASE_NS
        ):
            return RoundStep(serial, number, phase), data
    except (ValueError, KeyError, TypeError, RecursionError):
        return None
    return None


class RoundBarrier:
    def __init__(self, step):
        self.step = step
        self.receipts = {}

    def observe(self, step, data, robot):
        if step != self.step or data.get("robot_id") != robot or data.get("state") not in STATES:
            return
        previous = self.receipts.get(robot)
        if previous is None or data["sent_ns"] > previous["sent_ns"]:
            self.receipts[robot] = data

    def complete(self, now_ns):
        return all(
            (receipt := self.receipts.get(robot)) is not None
            and receipt["state"] == "完成" and 0 <= now_ns - receipt["sent_ns"] < LEASE_NS
            for robot in ROBOT_IDS
        )
