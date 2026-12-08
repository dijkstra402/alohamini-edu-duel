"""3×3 场地任意位置全局激光自动定位与 AMCL 同步（无需每次人工摆回固定起点）。

工作原理：
1. 若双车当前 AMCL 位姿的激光-地图墙面匹配率均 >= 80% 且双车间距 >= 0.85 m，
   则认为定位已牢牢锁定（例如连续多局对战），零耗时直接放行。
2. 否则（如冷启动或人工随意挪动车体后），在 3×3 场地内做向量化全图扫描匹配（~15 ms/车）
   提取前 4 个旋转对称候选位姿，并通过「双车激光互相命中对手」做 4×4 联合消歧，
   将唯一一致的物理位姿对发布至双车 `/initialpose` 并触发 AMCL 粒子收敛校验。
"""

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty

from .arena import ROBOT_IDS, Arena

A, B = ROBOT_IDS
LASER_OFFSET_X = 0.20
LASER_YAW_OFFSET = math.pi


def _load_map_grid(map_yaml: Path):
    cfg = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    res = float(cfg["resolution"])
    ox, oy = float(cfg["origin"][0]), float(cfg["origin"][1])
    raw = (map_yaml.parent / cfg["image"]).read_bytes()
    idx = 0
    tokens = []
    while len(tokens) < 4:
        while raw[idx] in b" \t\r\n":
            idx += 1
        if raw[idx : idx + 1] == b"#":
            while raw[idx : idx + 1] != b"\n":
                idx += 1
            continue
        j = idx
        while raw[j] not in b" \t\r\n":
            j += 1
        tokens.append(raw[idx:j].decode("ascii"))
        idx = j
    idx += 1
    w, h = int(tokens[1]), int(tokens[2])
    grid = np.frombuffer(raw[idx : idx + w * h], dtype=np.uint8).reshape(h, w)
    occ = grid < 100
    ys, xs = np.nonzero(occ)
    gy_g, gx_g = np.mgrid[0:h, 0:w]
    pts_g = np.stack([gx_g.ravel(), gy_g.ravel()], axis=1).astype(np.float32)
    pts_o = np.stack([xs, ys], axis=1).astype(np.float32)
    d2 = np.min(((pts_g[:, None, :] - pts_o[None, :, :]) ** 2).sum(axis=2), axis=1).reshape(h, w)
    score_map = np.exp(-d2 / (2.0 * (2.2**2))).astype(np.float32)
    wall_dist_m = (np.sqrt(d2) * res).astype(np.float32)
    return {
        "res": res,
        "ox": ox,
        "oy": oy,
        "w": w,
        "h": h,
        "occ": occ,
        "score_map": score_map,
        "wall_dist_m": wall_dist_m,
    }


def scan_to_base_points(scan: LaserScan, *, stride: int = 1, max_range: float = 5.0):
    angs = scan.angle_min + np.arange(len(scan.ranges), dtype=np.float32) * scan.angle_increment
    r = np.array(scan.ranges, dtype=np.float32)
    valid = np.isfinite(r) & (r >= scan.range_min) & (r <= min(scan.range_max, max_range))
    r = r[valid][::stride]
    ab = angs[valid][::stride] + LASER_YAW_OFFSET
    bx = LASER_OFFSET_X + r * np.cos(ab)
    by = r * np.sin(ab)
    return bx, by


def wall_fit_ratio(
    map_data,
    pose,
    bx,
    by,
    *,
    tol_m: float = 0.12,
    exclude_xy: tuple[float, float] | None = None,
    exclude_radius_m: float = 0.45,
) -> float:
    if len(bx) == 0:
        return 0.0
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * bx - s * by
    wy = y + s * bx + c * by
    gx = np.floor((wx - map_data["ox"]) / map_data["res"]).astype(np.int32)
    gy = map_data["h"] - 1 - np.floor((wy - map_data["oy"]) / map_data["res"]).astype(np.int32)
    inb = (gx >= 0) & (gx < map_data["w"]) & (gy >= 0) & (gy < map_data["h"])
    dists = np.where(
        inb,
        map_data["wall_dist_m"][np.clip(gy, 0, map_data["h"] - 1), np.clip(gx, 0, map_data["w"] - 1)],
        99.0,
    )
    if exclude_xy is not None:
        keep = np.hypot(wx - float(exclude_xy[0]), wy - float(exclude_xy[1])) > float(exclude_radius_m)
        if int(np.sum(keep)) >= 20:
            dists = dists[keep]
    return float(np.mean(dists <= tol_m))


def opponent_hit_count(map_data, self_pose, peer_xy, bx, by, *, hit_radius_m: float = 0.42) -> int:
    """统计本车激光点云中不属于静态地图墙、且落在对手候选位姿周围的回波点数。"""
    if len(bx) == 0:
        return 0
    x, y, yaw = self_pose
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + c * bx - s * by
    wy = y + s * bx + c * by
    gx = np.floor((wx - map_data["ox"]) / map_data["res"]).astype(np.int32)
    gy = map_data["h"] - 1 - np.floor((wy - map_data["oy"]) / map_data["res"]).astype(np.int32)
    inb = (gx >= 0) & (gx < map_data["w"]) & (gy >= 0) & (gy < map_data["h"])
    wdist = np.where(
        inb,
        map_data["wall_dist_m"][np.clip(gy, 0, map_data["h"] - 1), np.clip(gx, 0, map_data["w"] - 1)],
        0.0,
    )
    non_wall = wdist >= 0.14
    d_peer = np.hypot(wx - peer_xy[0], wy - peer_xy[1])
    return int(np.sum(non_wall & (d_peer <= hit_radius_m)))


def find_pose_modes(arena: Arena, map_data, bx, by, *, max_modes: int = 4):
    """在 3×3 场地内做粗到细向量化全局扫描匹配，返回前 max_modes 个离散模态。"""
    bx_c, by_c = bx[::3], by[::3]
    margin = 0.36
    lx_vals = np.arange(margin, arena.size[0] - margin + 1e-6, 0.14)
    ly_vals = np.arange(margin, arena.size[1] - margin + 1e-6, 0.14)
    c0, s0 = math.cos(arena.origin[2]), math.sin(arena.origin[2])
    lx_m, ly_m = np.meshgrid(lx_vals, ly_vals)
    wx_grid = arena.origin[0] + c0 * lx_m.ravel() - s0 * ly_m.ravel()
    wy_grid = arena.origin[1] + s0 * lx_m.ravel() + c0 * ly_m.ravel()

    ox, oy, res = map_data["ox"], map_data["oy"], map_data["res"]
    w, h, smap = map_data["w"], map_data["h"], map_data["score_map"]

    candidates = []
    for yaw in np.linspace(-math.pi, math.pi, 36, endpoint=False):
        cy, sy = math.cos(yaw), math.sin(yaw)
        rx = cy * bx_c - sy * by_c
        ry = sy * bx_c + cy * by_c
        gx = np.floor((wx_grid[:, None] + rx[None, :] - ox) / res).astype(np.int32)
        gy = h - 1 - np.floor((wy_grid[:, None] + ry[None, :] - oy) / res).astype(np.int32)
        inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
        sc = np.where(inb, smap[np.clip(gy, 0, h - 1), np.clip(gx, 0, w - 1)], 0.0).mean(axis=1)
        top_i = int(np.argmax(sc))
        candidates.append((float(sc[top_i]), float(wx_grid[top_i]), float(wy_grid[top_i]), float(yaw)))

    candidates.sort(reverse=True)
    modes = []
    for cand in candidates:
        if all(
            math.hypot(cand[1] - m[1], cand[2] - m[2]) > 0.45
            or abs(math.atan2(math.sin(cand[3] - m[3]), math.cos(cand[3] - m[3]))) > 0.60
            for m in modes
        ):
            modes.append(cand)
        if len(modes) >= max_modes:
            break

    refined = []
    for _, cx, cy_, cyaw in modes:
        dx_g, dy_g = np.meshgrid(np.linspace(-0.14, 0.14, 9), np.linspace(-0.14, 0.14, 9))
        rx_g, ry_g = cx + dx_g.ravel(), cy_ + dy_g.ravel()
        best = (-1.0, cx, cy_, cyaw)
        for dyaw in np.linspace(-0.18, 0.18, 9):
            yaw = math.atan2(math.sin(cyaw + dyaw), math.cos(cyaw + dyaw))
            c, s = math.cos(yaw), math.sin(yaw)
            rx = c * bx_c - s * by_c
            ry = s * bx_c + c * by_c
            gx = np.floor((rx_g[:, None] + rx[None, :] - ox) / res).astype(np.int32)
            gy = h - 1 - np.floor((ry_g[:, None] + ry[None, :] - oy) / res).astype(np.int32)
            inb = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
            sc = np.where(inb, smap[np.clip(gy, 0, h - 1), np.clip(gx, 0, w - 1)], 0.0).mean(axis=1)
            i = int(np.argmax(sc))
            if float(sc[i]) > best[0]:
                best = (float(sc[i]), float(rx_g[i]), float(ry_g[i]), float(yaw))
        refined.append(best)
    refined.sort(reverse=True)
    return refined


def _ang_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


def select_consistent_pair(arena: Arena, map_data, modes_a, modes_b, pts_a, pts_b, prev_poses=None):
    """结合地图匹配分、双车互见激光回波、最小车距，从 4×4 对称模态中选出唯一物理一致位姿对。"""
    best_pair = None
    best_total = -1e9
    for sa, ax, ay, ayaw in modes_a:
        pa = (ax, ay, ayaw)
        for sb, bx_, by_, byaw in modes_b:
            pb = (bx_, by_, byaw)
            sep = math.dist((ax, ay), (bx_, by_))
            if sep < 0.80:
                continue
            hits_a_sees_b = opponent_hit_count(map_data, pa, (bx_, by_), *pts_a)
            hits_b_sees_a = opponent_hit_count(map_data, pb, (ax, ay), *pts_b)
            mutual_bonus = 0.08 * min(hits_a_sees_b, 8) + 0.08 * min(hits_b_sees_a, 8)
            if hits_a_sees_b >= 2 and hits_b_sees_a >= 2:
                mutual_bonus += 0.35
            elif hits_a_sees_b == 0 or hits_b_sees_a == 0:
                mutual_bonus -= 0.30
            ang_ab = math.atan2(by_ - ay, bx_ - ax)
            ang_ba = math.atan2(ay - by_, ax - bx_)
            face_penalty = 0.03 * (_ang_diff(ayaw, ang_ab) + _ang_diff(byaw, ang_ba))
            prior_bonus = 0.0
            if prev_poses:
                if prev_poses.get(A) is not None:
                    prior_bonus -= 0.12 * math.dist((ax, ay), prev_poses[A][:2])
                    prior_bonus -= 0.28 * _ang_diff(ayaw, float(prev_poses[A][2]))
                if prev_poses.get(B) is not None:
                    prior_bonus -= 0.12 * math.dist((bx_, by_), prev_poses[B][:2])
                    prior_bonus -= 0.28 * _ang_diff(byaw, float(prev_poses[B][2]))
            else:
                # 冷启动完全对称时轻微偏好默认半区，确保同一坐标系下稳定一致
                prior_bonus -= 0.015 * (
                    math.dist((ax, ay), arena.starts[A][:2]) + math.dist((bx_, by_), arena.starts[B][:2])
                )
            total = sa + sb + mutual_bonus + prior_bonus - face_penalty
            if total > best_total:
                best_total = total
                best_pair = (pa, pb, hits_a_sees_b, hits_b_sees_a, sa, sb)
    if best_pair is None:
        raise RuntimeError("未能找到满足最小间距的双车全局定位解，请确认两车均在 3×3 围栏内")
    return best_pair


def _observe_car(domain_id: int, timeout_s: float = 3.0):
    ctx = Context()
    ctx.init(args=[], domain_id=domain_id)
    node = Node(f"auto_loc_obs_{domain_id}", context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    got = {"scan": None, "status": None}
    node.create_subscription(LaserScan, "/scan_filtered", lambda m: got.__setitem__("scan", m), qos_profile_sensor_data)
    node.create_subscription(String, "/duel/local_status", lambda m: got.__setitem__("status", json.loads(m.data)), 10)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s and (got["scan"] is None or got["status"] is None):
        ex.spin_once(timeout_sec=0.05)
    ex.shutdown()
    node.destroy_node()
    ctx.try_shutdown()
    if got["scan"] is None or got["status"] is None:
        raise RuntimeError(f"域 {domain_id} 未收到雷达或状态话题")
    return got["scan"], got["status"]


def _publish_initial_pose(domain_id: int, pose, updates: int = 10):
    ctx = Context()
    ctx.init(args=[], domain_id=domain_id)
    node = Node(f"auto_loc_set_{domain_id}", context=ctx)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    time.sleep(0.25)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x = float(pose[0])
    msg.pose.pose.position.y = float(pose[1])
    msg.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
    msg.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
    cov = [0.0] * 36
    cov[0] = 0.04
    cov[7] = 0.04
    cov[35] = 0.04
    msg.pose.covariance = cov
    for _ in range(3):
        pub.publish(msg)
        ex.spin_once(timeout_sec=0.05)
        time.sleep(0.08)
    cli = node.create_client(Empty, "/request_nomotion_update")
    if cli.wait_for_service(timeout_sec=3.0):
        for _ in range(updates):
            fut = cli.call_async(Empty.Request())
            t1 = time.monotonic()
            while not fut.done() and time.monotonic() - t1 < 1.0:
                ex.spin_once(timeout_sec=0.02)
            time.sleep(0.08)
    ex.shutdown()
    node.destroy_node()
    ctx.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arena", type=Path, required=True)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--domains", nargs=2, type=int, required=True)
    parser.add_argument("--force", action="store_true", help="忽略当前 AMCL 位姿，强制全图重新定位")
    parser.add_argument("--check-only", action="store_true", help="仅检查当前定位匹配率，不发布 /initialpose")
    parser.add_argument("--min-fit", type=float, default=0.80, help="免重定位的最低激光墙面匹配率")
    args = parser.parse_args(remove_ros_args()[1:] if argv is None else argv)

    arena = Arena.load(args.arena, args.map)
    map_data = _load_map_grid(args.map)
    doms = {A: args.domains[0], B: args.domains[1]}

    scans, statuses, pts, fits = {}, {}, {}, {}
    for rid in ROBOT_IDS:
        scans[rid], statuses[rid] = _observe_car(doms[rid])
        pts[rid] = scan_to_base_points(scans[rid])
        pose = statuses[rid].get("pose")
        fits[rid] = wall_fit_ratio(map_data, pose, *pts[rid]) if pose is not None else 0.0

    cur_a, cur_b = statuses[A].get("pose"), statuses[B].get("pose")
    cur_sep = math.dist(cur_a[:2], cur_b[:2]) if (cur_a and cur_b) else 0.0
    already_locked = (
        not args.force
        and cur_a is not None
        and cur_b is not None
        and statuses[A].get("online") is True
        and statuses[B].get("online") is True
        and fits[A] >= args.min_fit
        and fits[B] >= args.min_fit
        and cur_sep >= 0.85
    )

    if args.check_only or already_locked:
        summary = {
            "动作": "保持现有锁定" if already_locked else "仅只读检查",
            "已就绪": already_locked,
            "双车间距_m": round(cur_sep, 3),
            "匹配率": {k: round(fits[k] * 100, 1) for k in ROBOT_IDS},
            "位姿": {k: [round(v, 3) for v in statuses[k]["pose"]] if statuses[k].get("pose") else None for k in ROBOT_IDS},
        }
        print(json.dumps(summary, ensure_ascii=False))
        return 0 if (already_locked or args.check_only) else 1

    t0 = time.monotonic()
    modes_a = find_pose_modes(arena, map_data, *pts[A])
    modes_b = find_pose_modes(arena, map_data, *pts[B])
    prev = {A: cur_a if fits[A] >= 0.65 else None, B: cur_b if fits[B] >= 0.65 else None}
    pa, pb, hab, hba, sa, sb = select_consistent_pair(
        arena, map_data, modes_a, modes_b, pts[A], pts[B], prev_poses=prev if not args.force else None
    )
    elapsed_ms = round((time.monotonic() - t0) * 1000.0, 1)

    _publish_initial_pose(doms[A], pa)
    _publish_initial_pose(doms[B], pb)
    time.sleep(1.5)

    # 重定位后复验
    final_fits, final_poses, final_online = {}, {}, {}
    for rid in ROBOT_IDS:
        sc, st = _observe_car(doms[rid])
        p = st.get("pose")
        final_poses[rid] = [round(v, 3) for v in p] if p else None
        final_online[rid] = bool(st.get("online"))
        final_fits[rid] = round(wall_fit_ratio(map_data, p, *scan_to_base_points(sc)) * 100, 1) if p else 0.0

    summary = {
        "动作": "全图自动重定位完成",
        "搜索耗时_ms": elapsed_ms,
        "互见激光点数": {"A看B": hab, "B看A": hba},
        "复验在线": final_online,
        "复验匹配率_%": final_fits,
        "复验位姿": final_poses,
    }
    print(json.dumps(summary, ensure_ascii=False))
    ok = all(final_online.values()) and all(v >= 75.0 for v in final_fits.values())
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
