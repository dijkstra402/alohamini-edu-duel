#!/usr/bin/env python3
"""AlohaMini 宿主机屏幕界面唤醒守护进程（兼容树莓派 5 与犀牛派 AidLux）。

轮询本机 127.0.0.1:8765/status 中的 `show_panel_seq`：
一旦用户在手机网页端点击「一键唤醒 AB 屏幕界面」，立刻在宿主机执行亮屏、
关闭 GNOME 概览（如有），并按需拉起或重启全屏触屏控制面板。
"""

from __future__ import annotations

import json
import os
import pwd
import subprocess
import time
import urllib.request
from pathlib import Path

ONBOARD_DIR = Path(os.environ.get("ONBOARD_DIR", Path(__file__).resolve().parent))
ENV_FILE = ONBOARD_DIR / "config.env"


def load_http_port() -> int:
    port = os.environ.get("HTTP_PORT", "")
    if not port and ENV_FILE.is_file():
        for line in ENV_FILE.read_text(encoding="utf-8", errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("HTTP_PORT="):
                port = line.split("=", 1)[1].strip().strip('"').strip("'")
                break
    try:
        return int(port) if port else 8765
    except ValueError:
        return 8765


def detect_host_env() -> dict[str, str]:
    is_rhino = Path("/usr/local/bin/aidluxctl").exists()
    user = "aidlux" if is_rhino else "pi5"
    try:
        pw = pwd.getpwnam(user)
    except KeyError:
        uid_guess = ONBOARD_DIR.stat().st_uid
        pw = pwd.getpwuid(uid_guess)
        user = pw.pw_name
    uid = pw.pw_uid
    home = pw.pw_dir
    xdg_runtime = f"/run/user/{uid}"
    display = ":1" if is_rhino else ":0"
    wayland = "" if is_rhino else ("wayland-0" if Path(f"{xdg_runtime}/wayland-0").exists() else "")
    return {
        "is_rhino": "1" if is_rhino else "0",
        "user": user,
        "uid": str(uid),
        "home": home,
        "xdg_runtime": xdg_runtime,
        "display": display,
        "wayland": wayland,
    }


def _gnome_dbus_addr() -> str:
    try:
        res = subprocess.run(
            ["pgrep", "-x", "gnome-shell"],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=False,
        )
        for pid in res.stdout.split():
            env_path = Path(f"/proc/{pid}/environ")
            if env_path.is_file():
                for item in env_path.read_bytes().split(b"\x00"):
                    if item.startswith(b"DBUS_SESSION_BUS_ADDRESS="):
                        return item.split(b"=", 1)[1].decode("utf-8", errors="ignore")
    except Exception:
        pass
    return ""


def _hide_gnome_overview(host: dict[str, str]):
    dbus_addr = _gnome_dbus_addr() or f"unix:path={host['xdg_runtime']}/bus"
    env = dict(os.environ)
    env["DBUS_SESSION_BUS_ADDRESS"] = dbus_addr
    cmd = [
        "su",
        "-s",
        "/bin/bash",
        host["user"],
        "-c",
        (
            f'DBUS_SESSION_BUS_ADDRESS="{dbus_addr}" '
            "gdbus call --session --dest org.gnome.Shell --object-path /org/gnome/Shell "
            '--method org.freedesktop.DBus.Properties.Set org.gnome.Shell OverviewActive "<false>"'
        ),
    ]
    try:
        subprocess.run(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2.5, check=False)
    except Exception:
        pass


def _wake_x11(host: dict[str, str]):
    xauth = f"{host['home']}/.Xauthority"
    env_cmd = f'DISPLAY={host["display"]} '
    if Path(xauth).is_file():
        env_cmd += f'XAUTHORITY="{xauth}" '
    try:
        subprocess.run(
            ["su", "-s", "/bin/bash", host["user"], "-c", env_cmd + "xset s off -dpms s noblank dpms force on"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=2.5,
            check=False,
        )
    except Exception:
        pass


def _rhino_panel_mapped(host: dict[str, str]) -> bool:
    try:
        ps = subprocess.run(
            ["pgrep", "-u", host["user"], "-f", r"duel_panel(_rhino)?\.py"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=1.5,
            check=False,
        )
        if ps.returncode != 0:
            return False
        env = dict(os.environ)
        env["DISPLAY"] = host["display"]
        xauth = f"{host['home']}/.Xauthority"
        if Path(xauth).is_file():
            env["XAUTHORITY"] = xauth
        xw = subprocess.run(
            ["xwininfo", "-root", "-tree"],
            env=env,
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        return "AlohaMini" in xw.stdout
    except Exception:
        return False


def _launch_via_systemd(host: dict[str, str]):
    launch_sh = ONBOARD_DIR / "launch_panel.sh"
    for act in ("stop", "reset-failed"):
        subprocess.run(
            ["systemctl", act, "alohamini-panel-now"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=4.0,
            check=False,
        )
    cmd = [
        "systemd-run",
        "--unit=alohamini-panel-now",
        f"--property=User={host['user']}",
        f"--property=Environment=HOME={host['home']}",
        f"--property=Environment=DISPLAY={host['display']}",
        f"--property=Environment=XDG_RUNTIME_DIR={host['xdg_runtime']}",
        "--property=Environment=LANG=C.UTF-8",
    ]
    if host["wayland"]:
        cmd.append(f"--property=Environment=WAYLAND_DISPLAY={host['wayland']}")
    cmd.extend(["/bin/bash", str(launch_sh)])
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=6.0, check=False)


def wake_panel(host: dict[str, str]):
    print(f"[panel-watchdog] waking panel on {host['user']} display={host['display']}", flush=True)
    if host["is_rhino"] == "1":
        _hide_gnome_overview(host)
        _wake_x11(host)
        if not _rhino_panel_mapped(host):
            _launch_via_systemd(host)
    else:
        _wake_x11(host)
        _launch_via_systemd(host)


def main() -> int:
    port = load_http_port()
    url = f"http://127.0.0.1:{port}/status"
    host = detect_host_env()
    last_seq: int | None = None
    print(f"[panel-watchdog] started url={url} user={host['user']} display={host['display']} rhino={host['is_rhino']}", flush=True)

    while True:
        try:
            with urllib.request.urlopen(url, timeout=0.8) as resp:
                st = json.loads(resp.read().decode("utf-8"))
            seq = int(st.get("show_panel_seq", 0) or 0)
            if last_seq is None:
                last_seq = seq
            elif seq < last_seq:
                last_seq = seq
            elif seq > last_seq:
                last_seq = seq
                wake_panel(host)
        except Exception:
            pass
        time.sleep(0.6)


if __name__ == "__main__":
    raise SystemExit(main())
