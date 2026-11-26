"""单路速度输出与无接触底盘净空预检。"""

import math

from alohamini.schema import BodyVelocity

from .arena import BASE_RADIUS, Arena, Pose, segment_distance
from .peer_sync import PeerState
from .status import MAX_POSE_AGE

MAX_SPEED = 0.12
MAX_YAW_SPEED = 0.35
COMMAND_TIMEOUT = 0.15
LOOKAHEAD = 0.3
STOP = BodyVelocity()


class VelocityArbiter:
    def __init__(
        self,
        arena: Arena,
        *,
        max_speed: float = MAX_SPEED,
        max_yaw_speed: float = MAX_YAW_SPEED,
        base_radius: float = BASE_RADIUS,
        lookahead: float = LOOKAHEAD,
    ):
        if max_speed <= 0 or max_yaw_speed <= 0 or base_radius <= 0 or lookahead <= 0:
            raise ValueError("仲裁速度、半径与前瞻时间必须为正数")
        self.arena = arena
        self.max_speed = float(max_speed)
        self.max_yaw_speed = float(max_yaw_speed)
        self.base_radius = float(base_radius)
        self.lookahead = float(lookahead)
        self.enabled = False
        self.commands: dict[str, tuple[BodyVelocity, float]] = {}

    def enable(self, enabled: bool):
        self.commands.clear()
        self.enabled = enabled

    def submit(self, source: str, velocity: BodyVelocity, now: float):
        self.commands[source] = (velocity, now)

    def select(self, pose: Pose | None, peer: PeerState | None, now: float) -> BodyVelocity:
        if not self.enabled or pose is None or peer is None:
            self.commands.clear()
            return STOP
        for source in ("duel", "nav"):
            velocity, received = self.commands.get(source, (STOP, -math.inf))
            if now - received < COMMAND_TIMEOUT:
                return self.limit(velocity, pose, peer, now)
        return STOP

    def limit(
        self, velocity: BodyVelocity, pose: Pose, peer: PeerState, now: float
    ) -> BodyVelocity:
        vx, vy, wz = velocity.x_m_s, velocity.y_m_s, velocity.yaw_rad_s
        speed = math.hypot(vx, vy)
        if speed > self.max_speed:
            vx, vy = vx * (self.max_speed / speed), vy * (self.max_speed / speed)
        wz = min(self.max_yaw_speed, max(-self.max_yaw_speed, wz))
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        start = (x, y)
        end = (x + (vx * c - vy * s) * self.lookahead, y + (vx * s + vy * c) * self.lookahead)
        # 用转弯偏差上界扩张整条线段，避免只检查预测终点。
        arc_margin = min(speed, self.max_speed) * abs(wz) * self.lookahead**2 / 2
        wall_margin = self.base_radius + arc_margin
        if not self.arena.path_clear(start, end, wall_margin):
            # 若起点因人工摆位略贴边，仅允许明确远离围栏、向场内移动的脱困速度，严禁继续贴墙。
            ls, le = self.arena.local(start), self.arena.local(end)
            d_start = min(ls[0], self.arena.size[0] - ls[0], ls[1], self.arena.size[1] - ls[1])
            d_end = min(le[0], self.arena.size[0] - le[0], le[1], self.arena.size[1] - le[1])
            if not (self.arena.contains(end) and d_end > d_start + 1e-4 and d_start >= 0.35):
                return STOP
        # 确认对应本机发送时间，覆盖通信和收包排队。定位采样本身还有 TF 陈旧度。
        peer_travel = self.max_speed * (now - peer.confirmed_send_at + MAX_POSE_AGE + self.lookahead)
        separation = 2 * self.base_radius + peer_travel + arc_margin
        if segment_distance(start, end, peer.pose[:2]) <= separation:
            # 若起步或瞬时中心距略小于安全阈值，允许明确拉大双方间距的脱离速度，严禁继续逼近。
            d_start = math.dist(start, peer.pose[:2])
            d_end = math.dist(end, peer.pose[:2])
            if not (d_start >= 0.70 and d_end > d_start + 0.005):
                return STOP
        return BodyVelocity(vx, vy, wz)
