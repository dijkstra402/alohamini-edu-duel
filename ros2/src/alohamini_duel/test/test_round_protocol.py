import json
import time

from alohamini_duel.arena import ROBOT_IDS
from alohamini_duel.round_protocol import LEASE_NS, RoundBarrier, RoundStep, decode

A, B = ROBOT_IDS


def test_envelope_rejects_other_runs_and_delayed_messages():
    step = RoundStep(3, 1, "走位")
    packet = step.encode("本次仿真")
    sent = json.loads(packet)["sent_ns"]
    assert decode(packet, "本次仿真", sent)[0] == step
    assert decode(packet, "上次仿真", sent) is None
    assert decode(packet, "本次仿真", sent - 1) is None
    assert decode(packet, "本次仿真", sent + LEASE_NS) is None


def test_barrier_requires_both_fresh_confirmations_for_the_current_stage():
    step = RoundStep(9, 2, "走位")
    barrier = RoundBarrier(step)
    now = time.monotonic_ns()
    for other in (RoundStep(8, 2, "走位"), RoundStep(9, 1, "走位"), RoundStep(9, 2, "拉开")):
        barrier.observe(other, {"robot_id": A, "state": "完成", "sent_ns": now}, A)
    barrier.observe(step, {"robot_id": A, "state": "完成", "sent_ns": now}, B)
    assert not barrier.receipts
    barrier.observe(step, {"robot_id": A, "state": "完成", "sent_ns": now}, A)
    assert not barrier.complete(now)
    barrier.observe(step, {"robot_id": B, "state": "执行中", "sent_ns": now}, B)
    assert not barrier.complete(now)
    barrier.observe(step, {"robot_id": B, "state": "完成", "sent_ns": now + 1}, B)
    assert barrier.complete(now + 1)
    barrier.observe(step, {"robot_id": B, "state": "中断", "sent_ns": now + 2}, B)
    barrier.observe(step, {"robot_id": B, "state": "完成", "sent_ns": now + 1}, B)
    assert not barrier.complete(now + 2)
    barrier.observe(step, {"robot_id": B, "state": "完成", "sent_ns": now + 3}, B)
    assert not barrier.complete(now + LEASE_NS)
