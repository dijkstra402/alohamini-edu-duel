#!/usr/bin/env python3
"""AlohaMini 犀牛派 AidLux 超宽触屏击剑博弈控制台（2336×936 高分自适应 · libxft2 安全矢量 HUD 版）。"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import shutil
import struct
import subprocess
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
import urllib.error
import urllib.request
import wave
from pathlib import Path

BASE_DIR = Path(os.environ.get("ONBOARD_DIR", "/home/pi5/alohamini-duel-onboard"))
HTTP_BASE = os.environ.get("DUEL_API_URL", "http://127.0.0.1:8765")
ENV_FILE = BASE_DIR / "config.env"
VISION_PANEL_PPM = Path(os.environ.get("DUEL_VISION_PPM", "/tmp/duel_vision_panel.ppm"))
SFX_DIR = Path("/tmp/duel_sfx")
VOICE_DIR = Path(os.environ.get("DUEL_VOICE_DIR", str(BASE_DIR / "voice_sfx")))

IS_MAC = sys.platform == "darwin"
FONT_UI = "PingFang SC" if IS_MAC else "Noto Sans CJK SC"
FONT_MONO = "Menlo" if IS_MAC else "DejaVu Sans Mono"

_EMOJI_FALLBACK = {
    "👁": "◈",
    "🔁": "⇄",
    "⏱": "◉",
    "⏳": "◎",
    "🏆": "★",
    "🤺": "⚔",
    "🛡": "◆",
    "✨": "✦",
    "🤝": "⇄",
    "🙇": "◇",
    "\ufe0f": "",
    "\ufe0e": "",
}


def _safe_tk_text(text: str) -> str:
    """防止 Ubuntu 22.04 libxft2 2.3.4 渲染 Noto Color Emoji (BGRA) 时触发段错误。"""
    if IS_MAC or not text:
        return text
    out: list[str] = []
    for ch in text:
        if ch in _EMOJI_FALLBACK:
            rep = _EMOJI_FALLBACK[ch]
            if rep:
                out.append(rep)
        elif ord(ch) > 0xFFFF or 0x23E9 <= ord(ch) <= 0x23FA:
            continue
        else:
            out.append(ch)
    return "".join(out)

# ---- 视觉色板（深空黑曜石 + 赛博蓝/紫双阵营）----
C_BG = "#060a13"
C_GRID = "#0d1629"
C_CARD = "#0e1729"
C_CARD_ALT = "#111d33"
C_BORDER = "#1e2e4d"
C_BORDER_HI = "#2e446e"
C_TEXT = "#f8fafc"
C_TEXT_SUB = "#94a3b8"
C_TEXT_DIM = "#64748b"

C_TEAM_A = "#38bdf8"      # A 车：电光蓝
C_TEAM_A_BG = "#0c2d48"
C_TEAM_B = "#c084fc"      # B 车：霓虹紫
C_TEAM_B_BG = "#2e1065"

C_GREEN = "#22c55e"
C_GREEN_DEEP = "#059669"
C_GREEN_DARK = "#064e3b"
C_AMBER = "#f59e0b"
C_AMBER_DEEP = "#d97706"
C_ORANGE = "#f97316"
C_ORANGE_DEEP = "#ea580c"
C_RED = "#ef4444"
C_RED_DEEP = "#dc2626"
C_RED_DARK = "#7f1d1d"
C_CYAN = "#06b6d4"
C_CYAN_DEEP = "#0284c7"
C_BLUE = "#3b82f6"
C_BLUE_DEEP = "#2563eb"

PHASE_META = {
    "IDLE": ("待机就绪", C_GREEN, "#052e16"),
    "LOCALIZING": ("全图重定位中", C_AMBER, "#451a03"),
    "READY_WAIT": ("等待对手就绪", C_AMBER, "#451a03"),
    "COUNTDOWN": ("同步倒计时", C_ORANGE, "#431407"),
    "ARMING": ("双车同步使能", C_BLUE, "#172554"),
    "RAISING": ("亮剑敬礼中", C_CYAN, "#083344"),
    "FIGHTING": ("激战交锋中", C_CYAN, "#083344"),
    "CELEBRATING": ("胜负致意庆祝", "#facc15", "#422006"),
    "STOWING": ("赛后安全收臂", "#a855f7", "#3b0764"),
    "FINISHED": ("本局完赛", C_GREEN, "#052e16"),
    "ESTOP": ("已触发急停", C_RED, "#450a0a"),
    "ERROR": ("运行异常", C_RED, "#450a0a"),
    "OFFLINE": ("底层服务离线", C_TEXT_DIM, "#1e293b"),
}

COMBAT_ZH = {
    "idle": "待命",
    "approach": "逼近试探",
    "orbit": "游走寻隙",
    "circle": "绕步游走",
    "aim_lock": "锁瞄蓄力",
    "combo": "连招破防",
    "block": "看剑格挡",
    "sidestep_escape": "侧闪脱角",
    "feint": "假动作佯攻",
    "feint_1": "虚晃试探",
    "feint_2": "变向蓄力",
    "lunge": "重剑突刺",
    "thrust": "重剑突刺",
    "reset": "回撤重整",
    "clash": "剑刃交锋",
    "retreat": "拉开身位",
    "counter": "防反斩击",
}

THREAT_ZH = {
    "HIGH": ("高劈!", C_RED, "#450a0a"),
    "LEFT": ("左扫!", "#e879f9", "#3b0764"),
    "RIGHT": ("右扫!", "#e879f9", "#3b0764"),
    "LOW": ("低撩!", C_AMBER, "#451a03"),
    "CENTER": ("中路!", C_ORANGE, "#431407"),
    "NONE": ("未见", C_TEXT_DIM, "#131e33"),
}
OPEN_ZH = {
    "LEFT": ("左空档", C_CYAN, "#083344"),
    "RIGHT": ("右空档", C_CYAN, "#083344"),
    "HIGH": ("高位空", C_GREEN, "#052e16"),
    "CENTER": ("正中心", C_TEAM_A, "#0c2d48"),
    "NONE": ("待识别", C_TEXT_DIM, "#131e33"),
}


class SoundFX:
    """纯标准库合成 WAV 音效生成器（多谐波金属剑刃撞击/盾牌闷响/开闭幕礼号，兼容 PipeWire 与 PulseAudio）。"""

    SAMPLE_RATE = 22050

    def __init__(self, out_dir: Path = SFX_DIR, voice_dir: Path = VOICE_DIR):
        self.out_dir = out_dir
        self.voice_dir = voice_dir
        self._audio_env = self._build_audio_env()
        self.player = self._pick_audio_player(self._audio_env)
        self.files: dict[str, Path] = {}
        self.voices: dict[str, Path] = {}
        self._last_at: dict[str, float] = {}
        self._voice_proc: subprocess.Popen | None = None
        self._boost_system_volume(self._audio_env)
        self._generate_all()
        self._scan_voices()

    @staticmethod
    def _build_audio_env() -> dict[str, str]:
        env = dict(os.environ)
        env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
        if not env.get("PULSE_SERVER"):
            try:
                etc_env = Path("/etc/environment")
                if etc_env.is_file():
                    for line in etc_env.read_text(encoding="utf-8", errors="ignore").splitlines():
                        line = line.strip()
                        if line.startswith("PULSE_SERVER="):
                            val = line.split("=", 1)[1].strip().strip('"').strip("'")
                            if val:
                                env["PULSE_SERVER"] = val
                            break
            except Exception:
                pass
        return env

    @staticmethod
    def _pick_audio_player(env: dict[str, str]) -> str | None:
        pw_sock = Path(env.get("XDG_RUNTIME_DIR", "")) / "pipewire-0"
        if env.get("PULSE_SERVER") or not pw_sock.exists():
            candidates = ("paplay", "pw-play", "aplay", "afplay")
        else:
            candidates = ("pw-play", "paplay", "aplay", "afplay")
        for cmd in candidates:
            path = shutil.which(cmd)
            if path:
                return path
        return None

    @staticmethod
    def _boost_system_volume(env: dict[str, str] | None = None):
        """启动时校准宿主机 PipeWire/PulseAudio/ALSA 扬声器输出音量到展厅舒适响度 (78%)。"""
        if env is None:
            env = SoundFX._build_audio_env()
        pw_sock = Path(env.get("XDG_RUNTIME_DIR", "")) / "pipewire-0"
        wpctl = shutil.which("wpctl")
        if wpctl and pw_sock.exists():
            for args in (
                [wpctl, "set-mute", "@DEFAULT_AUDIO_SINK@", "0"],
                [wpctl, "set-volume", "@DEFAULT_AUDIO_SINK@", "0.78"],
            ):
                try:
                    subprocess.run(args, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1.5, check=False)
                except Exception:
                    pass
            return
        pactl = shutil.which("pactl")
        if pactl:
            for args in (
                [pactl, "set-sink-mute", "@DEFAULT_SINK@", "0"],
                [pactl, "set-sink-volume", "@DEFAULT_SINK@", "78%"],
            ):
                try:
                    subprocess.run(args, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1.5, check=False)
                except Exception:
                    pass
            return
        amixer = shutil.which("amixer")
        if amixer:
            try:
                subprocess.run([amixer, "sset", "Master", "78%", "unmute"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1.5, check=False)
            except Exception:
                pass

    def _scan_voices(self):
        self.voices.clear()
        dirs = [self.voice_dir, Path(__file__).resolve().parent / "voice_sfx"]
        for d in dirs:
            if d.is_dir():
                for p in d.glob("*.wav"):
                    self.voices.setdefault(p.stem, p)

    @classmethod
    def _pack_samples(cls, samples: list[float]) -> bytes:
        frames = bytearray(len(samples) * 2)
        for i, s in enumerate(samples):
            val = int(max(-32767, min(32767, s * 32767.0)))
            struct.pack_into("<h", frames, i * 2, val)
        return bytes(frames)

    @classmethod
    def _synth(cls, segments: list[tuple[float, float, float, float]]) -> bytes:
        """segments: [(freq_start, freq_end, dur_s, amp), ...]"""
        sr = cls.SAMPLE_RATE
        out: list[float] = []
        for f0, f1, dur, amp in segments:
            n = max(1, int(sr * dur))
            phase = 0.0
            for i in range(n):
                u = i / float(n)
                freq = f0 + (f1 - f0) * u
                env = min(1.0, i / max(1.0, 0.010 * sr)) * math.exp(-3.4 * u)
                tone = 0.72 * math.sin(phase) + 0.22 * math.sin(2.0 * phase) + 0.06 * math.sin(3.0 * phase)
                out.append(amp * env * tone)
                phase += 2.0 * math.pi * freq / sr
        return cls._pack_samples(out)

    @classmethod
    def _synth_metal_clash(cls, dur_s: float = 0.28) -> bytes:
        """剑刃钢片交击音：12ms 锐利高频噪声瞬态 + 5 路非谐波钢片振鸣叠加。"""
        sr = cls.SAMPLE_RATE
        n = max(1, int(sr * dur_s))
        rng = random.Random(42)
        modes = [
            (1480.0, 0.26, 7.5),
            (2370.0, 0.24, 9.0),
            (3510.0, 0.18, 12.0),
            (4920.0, 0.14, 15.0),
            (6180.0, 0.10, 18.0),
        ]
        phases = [0.0] * len(modes)
        out: list[float] = []
        noise_n = max(1, int(0.012 * sr))
        for i in range(n):
            t = i / float(sr)
            atk = min(1.0, i / max(1.0, 0.002 * sr))
            sig = 0.0
            for idx, (freq, amp, decay) in enumerate(modes):
                sig += amp * math.exp(-decay * t) * math.sin(phases[idx])
                phases[idx] += 2.0 * math.pi * freq / sr
            if i < noise_n:
                sig += 0.34 * (1.0 - i / float(noise_n)) * rng.uniform(-1.0, 1.0)
            out.append(max(-0.96, min(0.96, 1.15 * atk * sig)))
        return cls._pack_samples(out)

    @classmethod
    def _synth_shield_block(cls, dur_s: float = 0.22) -> bytes:
        """盾牌格挡反震音：厚重低频冲击 + 短促金属刮擦泛音。"""
        sr = cls.SAMPLE_RATE
        n = max(1, int(sr * dur_s))
        rng = random.Random(42)
        p_body = 0.0
        p_m1 = 0.0
        p_m2 = 0.0
        out: list[float] = []
        noise_n = max(1, int(0.018 * sr))
        for i in range(n):
            t = i / float(sr)
            u = i / float(n)
            f_body = 155.0 + (92.0 - 155.0) * min(1.0, u * 1.6)
            body = 0.72 * math.exp(-14.0 * t) * math.sin(p_body)
            scrape = 0.26 * math.exp(-20.0 * t) * (math.sin(p_m1) + 0.6 * math.sin(p_m2))
            p_body += 2.0 * math.pi * f_body / sr
            p_m1 += 2.0 * math.pi * 2180.0 / sr
            p_m2 += 2.0 * math.pi * 3290.0 / sr
            burst = 0.28 * (1.0 - i / float(noise_n)) * rng.uniform(-1.0, 1.0) if i < noise_n else 0.0
            atk = min(1.0, i / max(1.0, 0.003 * sr))
            out.append(max(-0.96, min(0.96, atk * (body + scrape + burst))))
        return cls._pack_samples(out)

    @classmethod
    def _synth_chord_seq(cls, notes: list[tuple[list[float], float, float]]) -> bytes:
        """多和弦礼号音：notes = [([f1, f2, ...], dur_s, amp), ...]"""
        sr = cls.SAMPLE_RATE
        out: list[float] = []
        for freqs, dur, amp in notes:
            n = max(1, int(sr * dur))
            phases = [0.0] * len(freqs)
            k = 1.0 / max(1, len(freqs))
            for i in range(n):
                u = i / float(n)
                env = min(1.0, i / max(1.0, 0.015 * sr)) * math.exp(-2.8 * u)
                val = 0.0
                for idx, f in enumerate(freqs):
                    p = phases[idx]
                    val += 0.72 * math.sin(p) + 0.22 * math.sin(2.0 * p) + 0.06 * math.sin(3.0 * p)
                    phases[idx] += 2.0 * math.pi * f / sr
                out.append(max(-0.95, min(0.95, amp * env * k * val)))
        return cls._pack_samples(out)

    def _write_wav(self, name: str, raw_pcm: bytes):
        path = self.out_dir / f"{name}.wav"
        with wave.open(str(path), "wb") as wf:
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(self.SAMPLE_RATE)
            wf.writeframes(raw_pcm)
        self.files[name] = path

    def _generate_all(self):
        try:
            self.out_dir.mkdir(parents=True, exist_ok=True)
            self._write_wav("beep", self._synth([(880.0, 880.0, 0.09, 0.78)]))
            self._write_wav(
                "salute",
                self._synth_chord_seq([
                    ([523.25, 659.25], 0.13, 0.80),
                    ([659.25, 783.99], 0.13, 0.84),
                    ([783.99, 1046.5], 0.24, 0.90),
                ]),
            )
            self._write_wav("start", self._synth([(660.0, 660.0, 0.08, 0.80), (1320.0, 1320.0, 0.16, 0.90)]))
            self._write_wav("clash", self._synth_metal_clash(0.28))
            self._write_wav("block", self._synth_shield_block(0.22))
            self._write_wav("score", self._synth([(880.0, 880.0, 0.09, 0.80), (1175.0, 1175.0, 0.14, 0.90)]))
            self._write_wav(
                "victory",
                self._synth_chord_seq([
                    ([523.25, 659.25], 0.11, 0.82),
                    ([659.25, 783.99], 0.11, 0.84),
                    ([783.99, 987.77], 0.12, 0.88),
                    ([1046.5, 1318.5, 1567.98], 0.30, 0.92),
                ]),
            )
            self._write_wav(
                "bow",
                self._synth_chord_seq([
                    ([587.33], 0.14, 0.78),
                    ([523.25], 0.15, 0.76),
                    ([392.00, 493.88], 0.24, 0.80),
                ]),
            )
            self._write_wav(
                "draw",
                self._synth_chord_seq([
                    ([523.25, 659.25, 783.99], 0.16, 0.82),
                    ([587.33, 783.99, 987.77], 0.24, 0.86),
                ]),
            )
            self._write_wav(
                "finish",
                self._synth([(523.0, 523.0, 0.11, 0.80), (659.0, 659.0, 0.11, 0.84), (1046.0, 1046.0, 0.20, 0.92)]),
            )
            self._write_wav("estop", self._synth([(420.0, 420.0, 0.11, 0.86), (320.0, 320.0, 0.15, 0.92)]))
        except Exception:
            self.files.clear()

    def play(self, name: str, cooldown_s: float = 0.25):
        if not self.player or name not in self.files:
            return
        now = time.monotonic()
        if now - self._last_at.get(name, -math.inf) < cooldown_s:
            return
        self._last_at[name] = now
        try:
            proc = subprocess.Popen(
                [self.player, str(self.files[name])],
                env=self._audio_env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            threading.Thread(target=proc.wait, daemon=True).start()
        except Exception:
            pass

    def play_voice(self, name: str, cooldown_s: float = 4.0):
        if not self.player or name not in self.voices:
            return
        if self._voice_proc is not None and self._voice_proc.poll() is None:
            return
        now = time.monotonic()
        vkey = f"__voice_{name}"
        if now - self._last_at.get(vkey, -math.inf) < cooldown_s:
            return
        self._last_at[vkey] = now
        try:
            proc = subprocess.Popen(
                [self.player, str(self.voices[name])],
                env=self._audio_env,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self._voice_proc = proc
            threading.Thread(target=proc.wait, daemon=True).start()
        except Exception:
            pass


def load_config() -> dict[str, str]:
    cfg = {"ROBOT_ID": "sword_a", "ROLE_NAME": "A 车·右手剑", "DEFAULT_PEER_IP": "10.42.0.2"}
    if ENV_FILE.exists():
        for line in ENV_FILE.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                cfg[k.strip()] = v.strip().strip('"').strip("'")
    return cfg


def api_get(path: str, timeout: float = 0.8) -> dict | None:
    try:
        with urllib.request.urlopen(f"{HTTP_BASE}{path}", timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception:
        return None


def api_post(path: str, payload: dict | None = None, timeout: float = 1.5) -> dict | None:
    data = json.dumps(payload or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{HTTP_BASE}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception as exc:
        return {"ok": False, "message": str(exc)}


def demo_status(mode: str = "fighting") -> dict | None:
    if mode == "offline":
        return None
    base = {
        "robot_id": "sword_a",
        "peer_id": "shield_b",
        "peer_ip": "10.42.0.2",
        "peer_connected": True,
        "duel_base_online": True,
        "peer_duel_online": True,
        "bridge_ok": True,
        "bridge_msg": "ok",
        "peer_bridge_ok": True,
        "battery_v": 11.5,
        "peer_battery_v": 11.2,
        "fit_pct": 96.4,
        "peer_fit_pct": 94.8,
        "pose": [-0.62, 0.12, 0.08],
        "dist_m": 1.26,
        "phase": "IDLE",
        "combat_state": "idle",
        "local_ready": False,
        "peer_ready": True,
        "countdown_s": 0.0,
        "scores": {"sword_a": 3, "shield_b": 2},
        "clash_count": 5,
        "target_clashes": 8,
        "tempo_mode": "压迫追分",
        "vision_online": True,
        "vision_fps": 15.0,
        "vision_threat": "HIGH",
        "vision_open_side": "RIGHT",
        "vision_contact": True,
        "arms_enabled": True,
        "arms_ready": True,
        "motion_enabled": False,
        "actuator_enabled": False,
        "last_event": "直连链路稳定（1.8 ms），对手已就绪，点击「开始击剑博弈」即刻开战",
        "error_msg": "",
    }
    if mode == "fighting":
        base.update(
            phase="FIGHTING",
            combat_state="thrust",
            local_ready=True,
            peer_ready=True,
            motion_enabled=True,
            actuator_enabled=True,
            dist_m=1.18,
            last_event="第 5 回合：A 车重剑突刺命中得分！当前比分 3 : 2",
        )
    elif mode == "countdown":
        base.update(
            phase="COUNTDOWN",
            countdown_s=2.4,
            local_ready=True,
            peer_ready=True,
            scores={"sword_a": 0, "shield_b": 0},
            clash_count=0,
            last_event="双方就绪！3 秒后同步开战，请退至围栏外！",
        )
    elif mode == "estop":
        base.update(
            phase="ESTOP",
            local_ready=False,
            peer_ready=False,
            last_event="【急停已触发】双车底盘与双臂已毫秒级刹车禁用",
        )
    return base


def round_rect_points(x1: float, y1: float, x2: float, y2: float, r: float) -> list[float]:
    r = max(2.0, min(r, (x2 - x1) / 2.0, (y2 - y1) / 2.0))
    return [
        x1 + r, y1,
        x1 + r, y1,
        x2 - r, y1,
        x2 - r, y1,
        x2, y1,
        x2, y1 + r,
        x2, y1 + r,
        x2, y2 - r,
        x2, y2 - r,
        x2, y2,
        x2 - r, y2,
        x2 - r, y2,
        x1 + r, y2,
        x1 + r, y2,
        x1, y2,
        x1, y2 - r,
        x1, y2 - r,
        x1, y1 + r,
        x1, y1 + r,
        x1, y1,
    ]


class DuelPanelApp:
    def __init__(self, root: tk.Tk, cfg: dict[str, str], demo_mode: str | None = None, fullscreen: bool = False):
        self.root = root
        self.cfg = cfg
        self.demo_mode = demo_mode
        self.robot_id = cfg.get("ROBOT_ID", "sword_a")
        self.is_a = self.robot_id == "sword_a"
        self.role_name = cfg.get("ROLE_NAME", "A 车·右手剑" if self.is_a else "B 车·右手剑")
        self.self_tag = "A 车" if self.is_a else "B 车"
        self.peer_tag = "B 车" if self.is_a else "A 车"
        self.self_color = C_TEAM_A if self.is_a else C_TEAM_B
        self.self_bg = C_TEAM_A_BG if self.is_a else C_TEAM_B_BG
        self.peer_color = C_TEAM_B if self.is_a else C_TEAM_A
        self.peer_bg = C_TEAM_B_BG if self.is_a else C_TEAM_A_BG

        self.status: dict | None = demo_status(demo_mode) if demo_mode else None
        self.busy_stack = False
        self.arms_enabled = True
        self.auto_loop_enabled = False
        self.fullscreen = bool(fullscreen)
        self.local_event = "正在连接本机端侧博弈引擎..."
        self.local_event_until = 0.0

        self._hitboxes: list[tuple[str, float, float, float, float]] = []
        self._pressed_id: str | None = None
        self._press_xy: tuple[float, float] = (0.0, 0.0)
        self._pulse_phase = 0.0
        self._w = 1024
        self._h = 564
        self._font_scale = 1.0
        self._font_banner = tkfont.Font(root=root, family=FONT_UI, size=12, weight="bold")
        self._font_sub = tkfont.Font(root=root, family=FONT_UI, size=10, weight="bold")
        self._font_meas = tkfont.Font(root=root, family=FONT_UI, size=11, weight="bold")
        self.sfx = SoundFX()
        self._vision_photo_raw = None
        self._vision_photo = None
        self._vision_mtime: float = -1.0
        self._vision_zoom_key = None
        self._flash_color: str = C_CYAN
        self._flash_text: str = ""
        self._flash_until: float = 0.0
        self._prev_phase: str | None = None
        self._prev_cd_int: int | None = None
        self._prev_impacts: int = 0
        self._prev_vcontact: bool = False
        self._prev_scores: tuple[int, int] | None = None
        self._prev_event: str = ""
        self._prev_combo: str = ""
        self._low_batt_ticks: int = 0
        self._last_show_panel_seq: int | None = None
        self._showcase_zh = {
            "infinity_flourish": "剑花破空",
            "dragon_ascent": "潜龙升天",
            "backhand_whip": "反手鞭斩",
            "tempest_four_hit": "疾风四连斩",
            "shield_ram_riposte": "铁壁盾冲",
            "twister_waltz": "双旋剑舞",
            "imperial_finisher": "天穹绝杀",
            "fencer_trifecta": "西洋三连刺",
        }

        root.title(f"AlohaMini 端侧击剑博弈 · {self.role_name}")
        root.configure(bg=C_BG)
        root.geometry("1024x564+0+0")
        root.minsize(960, 520)

        self.canvas = tk.Canvas(
            root,
            bg=C_BG,
            highlightthickness=0,
            bd=0,
            width=self._w,
            height=self._h,
        )
        self.canvas.pack(fill="both", expand=True)

        self.canvas.bind("<Configure>", self._on_resize)
        self.canvas.bind("<ButtonPress-1>", self._on_press)
        self.canvas.bind("<ButtonRelease-1>", self._on_release)
        self.canvas.bind("<Motion>", self._on_motion)

        # 键盘快捷键：空格/Esc 一键急停，F11 全屏
        root.bind("<Escape>", lambda _e: self.on_estop())
        root.bind("<space>", lambda _e: self.on_estop())
        root.bind("<F11>", lambda _e: self.on_toggle_fullscreen())

        if self.fullscreen:
            try:
                root.attributes("-fullscreen", True)
            except Exception:
                pass
            root.after(250, lambda: self.fullscreen and root.attributes("-fullscreen", True))

        self._redraw()
        self._animate()
        if not self.demo_mode:
            self._poll()

    # ---------------- 交互事件 ----------------
    def _on_resize(self, ev):
        if ev.width >= 300 and ev.height >= 200:
            self._w = ev.width
            self._h = ev.height
            self._redraw()

    def _hit_test(self, x: float, y: float) -> str | None:
        for bid, x1, y1, x2, y2 in reversed(self._hitboxes):
            if x1 <= x <= x2 and y1 <= y <= y2:
                return bid
        return None

    def _on_motion(self, ev):
        bid = self._hit_test(ev.x, ev.y)
        self.canvas.configure(cursor="hand2" if bid else "")

    def _on_press(self, ev):
        bid = self._hit_test(ev.x, ev.y)
        if bid:
            self._pressed_id = bid
            self._press_xy = (float(ev.x), float(ev.y))
            self._redraw()

    def _on_release(self, ev):
        pressed = self._pressed_id
        px, py = self._press_xy
        self._pressed_id = None
        if not pressed:
            return
        hit = self._hit_test(ev.x, ev.y)
        moved = math.hypot(float(ev.x) - px, float(ev.y) - py)
        self._redraw()
        # 电容触屏容错：抬手时仍在目标区内，或手指抖动位移 < 48px 均视为有效点击
        if hit != pressed and moved > 48.0:
            return
        print(f"[panel] tap={pressed} at ({ev.x},{ev.y}) moved={moved:.1f}", flush=True)
        if pressed == "start":
            self.on_start_or_cancel()
        elif pressed == "estop":
            self.on_estop()
        elif pressed == "reloc":
            self.on_reloc()
        elif pressed == "boot":
            self.on_start_services(restart_host=True)
        elif pressed == "arms":
            self.on_toggle_arms()
        elif pressed == "auto_loop":
            self.on_toggle_auto_loop()
        elif pressed == "fullscreen":
            self.on_toggle_fullscreen()

    # ---------------- 业务动作（与原版 100% 兼容） ----------------
    def _set_local_event(self, text: str, hold_s: float = 4.0):
        self.local_event = text
        self.local_event_until = time.monotonic() + hold_s
        self._redraw()

    def on_toggle_fullscreen(self):
        self.fullscreen = not self.fullscreen
        try:
            self.root.attributes("-fullscreen", self.fullscreen)
        except Exception:
            pass
        self._redraw()

    def on_start_or_cancel(self):
        if self.demo_mode:
            self._set_local_event("演示模式：点击了主操作按钮")
            return
        st = self.status
        if st is None:
            self.on_start_services(restart_host=False)
            return
        if not st.get("bridge_ok", False):
            self.on_start_services(restart_host=True)
            return
        phase = st.get("phase", "IDLE")
        if phase in ("READY_WAIT", "LOCALIZING", "COUNTDOWN"):
            threading.Thread(target=lambda: api_post("/cancel"), daemon=True).start()
            self._set_local_event("正在取消准备...")
        elif phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
            self.on_estop()
        else:
            threading.Thread(target=self._do_ready, daemon=True).start()
            self._set_local_event("已发送本机就绪信号...")

    def _do_ready(self):
        res = api_post("/ready")
        if res and not res.get("ok", True):
            msg = res.get("message", "")
            self.root.after(0, lambda: self._set_local_event(f"无法准备：{msg}", 5.0))

    def on_estop(self):
        if self.demo_mode:
            self.status = demo_status("estop")
            self._set_local_event("【演示】已触发紧急停止！")
            return
        threading.Thread(
            target=lambda: api_post("/estop", {"reason": f"{self.role_name} 屏幕急停按钮触发"}, timeout=1.0),
            daemon=True,
        ).start()
        estop_sh = BASE_DIR / "estop_onboard.sh"
        if estop_sh.exists():
            threading.Thread(
                target=lambda: subprocess.run(["bash", str(estop_sh)], check=False),
                daemon=True,
            ).start()
        self._set_local_event("【急停已触发】双车立即刹车禁用！", 6.0)

    def on_reloc(self):
        if self.demo_mode:
            self._set_local_event("演示模式：已发起雷达对手锁定")
            return
        threading.Thread(target=lambda: api_post("/reloc"), daemon=True).start()
        if self.status and self.status.get("map_free"):
            self._set_local_event("正在通过激光雷达锁定前方对手...")
        else:
            self._set_local_event("已发起双车全图自动重定位...")

    def on_toggle_arms(self):
        self.arms_enabled = not self.arms_enabled
        if not self.demo_mode:
            val = self.arms_enabled
            threading.Thread(target=lambda: api_post("/arms", {"enabled": val}), daemon=True).start()
        self._set_local_event("已开启双臂挥剑动作" if self.arms_enabled else "已切换为仅底盘移动模式")

    def on_toggle_auto_loop(self):
        self.auto_loop_enabled = not self.auto_loop_enabled
        if not self.demo_mode:
            val = self.auto_loop_enabled
            threading.Thread(target=lambda: api_post("/auto_loop", {"enabled": val}), daemon=True).start()
        self._set_local_event(
            "已开启展厅无人值守自动循环（每局结束散热 25 秒自动开下一场）"
            if self.auto_loop_enabled
            else "已关闭展厅自动循环模式"
        )

    def on_start_services(self, *, restart_host: bool = False):
        if self.demo_mode:
            self._set_local_event("演示模式：底层服务运行正常")
            return
        if self.busy_stack:
            return
        self.busy_stack = True
        self._set_local_event(
            "正在重启 Host、激光雷达与端侧控制栈（约 18 秒）..."
            if restart_host
            else "正在拉起本机 Host、激光雷达与端侧控制栈（约 15 秒）...",
            22.0,
        )

        def worker():
            start_sh = BASE_DIR / "start_onboard.sh"
            cmd = ["bash", str(start_sh)] + (["--restart-host"] if restart_host else [])
            rc = subprocess.run(cmd, check=False).returncode

            def done():
                self.busy_stack = False
                self._set_local_event("底层服务已启动就绪！" if rc == 0 else f"服务启动异常 (rc={rc})", 6.0)

            self.root.after(0, done)

        threading.Thread(target=worker, daemon=True).start()

    def _poll(self):
        def fetch():
            st = api_get("/status", timeout=0.6)
            self.root.after(0, lambda: self._on_status(st))

        threading.Thread(target=fetch, daemon=True).start()
        self.root.after(280, self._poll)

    def _trigger_flash(self, color: str, text: str, duration_s: float, sfx_name: str | None = None):
        self._flash_color = color
        self._flash_text = text
        self._flash_until = time.monotonic() + duration_s
        if sfx_name:
            self.sfx.play(sfx_name)

    def _on_status(self, st: dict | None):
        if st is not None:
            phase = str(st.get("phase", "IDLE"))
            sc = st.get("scores", {}) or {}
            sa = int(sc.get("sword_a", 0))
            sb = int(sc.get("shield_b", 0))
            impacts = int(st.get("impact_count", 0) or 0)
            vcontact = bool(st.get("vision_contact", False))
            ev = str(st.get("last_event", "") or "")
            combo_now = str(st.get("combo_name", "") or "")

            rid = str(st.get("robot_id", self.robot_id))
            voice_host = bool(st.get("standalone")) or (rid == "sword_a")
            batt_v = float(st.get("battery_v", 0.0) or 0.0)

            if self._prev_phase is not None:
                if phase == "COUNTDOWN":
                    cd_i = max(1, int(math.ceil(float(st.get("countdown_s", 0.0) or 0.0))))
                    if self._prev_phase != "COUNTDOWN" and voice_host and "散热完成" in ev:
                        self.sfx.play_voice("v_loop_next", cooldown_s=10.0)
                    if cd_i != self._prev_cd_int:
                        self._prev_cd_int = cd_i
                        self._trigger_flash(C_AMBER, f"◉ 准备开战  {cd_i}", 0.38, "beep")
                else:
                    self._prev_cd_int = None

                if phase == "RAISING" and self._prev_phase != "RAISING":
                    self._trigger_flash(C_CYAN, "⚔ 双方面对面亮剑敬礼！", 0.90, "salute")
                    if voice_host:
                        self.sfx.play_voice("v_start", cooldown_s=6.0)
                elif phase == "FIGHTING" and self._prev_phase != "FIGHTING":
                    self._trigger_flash(C_CYAN, "⚔  入架完成 · 激战开始！", 0.65, "start")
                    if voice_host:
                        self.sfx.play_voice("v_fight", cooldown_s=6.0)
                elif phase == "CELEBRATING" and self._prev_phase != "CELEBRATING":
                    my_s = sa if rid == "sword_a" else sb
                    opp_s = sb if rid == "sword_a" else sa
                    if my_s > opp_s:
                        self._trigger_flash("#facc15", f"★ 胜利！高举长剑庆祝！  A {sa} : {sb} B", 1.80, "victory")
                    elif my_s < opp_s:
                        self._trigger_flash(C_CYAN, f"◇ 精彩对决 · 收剑致意  A {sa} : {sb} B", 1.80, "bow")
                    else:
                        self._trigger_flash(C_GREEN, f"⇄ 势均力敌 · 举剑互礼  A {sa} : {sb} B", 1.80, "draw")
                    if voice_host:
                        if sa > sb:
                            self.sfx.play_voice("v_win_a", cooldown_s=5.0)
                        elif sb > sa:
                            self.sfx.play_voice("v_win_b", cooldown_s=5.0)
                        else:
                            self.sfx.play_voice("v_draw", cooldown_s=5.0)
                elif phase == "FINISHED" and self._prev_phase != "FINISHED":
                    finish_sfx = None if self._prev_phase in ("STOWING", "CELEBRATING") else "finish"
                    self._trigger_flash("#facc15", f"★ 本局完赛  A {sa} : {sb} B", 0.90, finish_sfx)
                elif phase == "ESTOP" and self._prev_phase != "ESTOP":
                    self._trigger_flash(C_RED, "■  已触发紧急停止", 0.80, "estop")
                elif phase == "FIGHTING":
                    if self._prev_scores is not None and (sa, sb) != self._prev_scores and (sa + sb) > sum(self._prev_scores):
                        self._trigger_flash(C_GREEN, f"★ 得分！当前 A {sa} : {sb} B", 0.70, "score")
                        if voice_host:
                            self.sfx.play_voice("v_hit" if "命中" in ev else "v_block", cooldown_s=5.5)
                    elif ev != self._prev_event and "变招" in ev:
                        self._trigger_flash(C_AMBER, "◈  视觉临场变招破防！", 0.55, "clash")
                    elif ev != self._prev_event and ("盾牌" in ev or "格挡" in ev or "换权" in ev):
                        self._trigger_flash(C_BLUE, "◆  盾挡反击！", 0.50, "block")
                        if voice_host:
                            self.sfx.play_voice("v_block", cooldown_s=5.5)
                    elif impacts > self._prev_impacts:
                        imp_kind = str(st.get("last_impact_kind", "") or "")
                        if "shield" in imp_kind:
                            self._trigger_flash(C_BLUE, "◆ 盾牌硬挡反震！", 0.45, "block")
                            if voice_host:
                                self.sfx.play_voice("v_block", cooldown_s=5.5)
                        else:
                            self._trigger_flash("#38bdf8", "⚡ 剑刃金属交击！", 0.45, "clash")
                    elif vcontact and not self._prev_vcontact:
                        self._trigger_flash("#38bdf8", "⚡ 剑盾交锋碰撞！", 0.45, "clash")
                    elif combo_now in self._showcase_zh and (combo_now != self._prev_combo or (ev != self._prev_event and "绝学【" in ev)):
                        self._trigger_flash("#e879f9", f"✦ 绝学 · {self._showcase_zh[combo_now]}！", 0.65, "clash")

                if 1.0 < batt_v < 10.8:
                    self._low_batt_ticks += 1
                else:
                    self._low_batt_ticks = 0
                if self._low_batt_ticks >= 5 or (ev != self._prev_event and "电量偏低" in ev):
                    self.sfx.play_voice("v_low_bat", cooldown_s=45.0)

            self._prev_phase = phase
            self._prev_scores = (sa, sb)
            self._prev_impacts = impacts
            self._prev_vcontact = vcontact
            self._prev_event = ev
            self._prev_combo = combo_now

        self.status = st
        if st is not None:
            sp_seq = int(st.get("show_panel_seq", 0) or 0)
            if self._last_show_panel_seq is None:
                self._last_show_panel_seq = sp_seq
            elif sp_seq < self._last_show_panel_seq:
                self._last_show_panel_seq = sp_seq
            elif sp_seq > self._last_show_panel_seq:
                self._last_show_panel_seq = sp_seq
                self.fullscreen = True
                try:
                    self.root.deiconify()
                    self.root.lift()
                    self.root.attributes("-fullscreen", True)
                    self.root.focus_force()
                except Exception:
                    pass
                self._set_local_event("📱 手机端已触发唤醒并置顶对战屏幕", 3.0)
        if st is not None and "arms_enabled" in st:
            self.arms_enabled = bool(st["arms_enabled"])
        if st is not None and "auto_loop_enabled" in st:
            self.auto_loop_enabled = bool(st["auto_loop_enabled"])
        if st is None:
            sig = None
        else:
            sig = (
                phase,
                sa,
                sb,
                int(st.get("clash_count", 0) or 0),
                bool(st.get("bridge_ok")),
                bool(st.get("peer_connected")),
                bool(st.get("opp_detected")),
                int(round(float(st.get("fit_pct", 0.0) or 0.0))),
                bool(st.get("local_ready")),
                bool(st.get("peer_ready")),
                bool(st.get("arms_enabled")),
                bool(st.get("auto_loop_enabled")),
                int(math.ceil(float(st.get("auto_loop_rem_s", 0.0) or 0.0))),
                ev,
            )
        sentinel = object()
        prev_sig = getattr(self, "_last_ui_sig", sentinel)
        if sig != prev_sig:
            self._last_ui_sig = sig
            self._redraw()

    def _refresh_vision_photo(self):
        try:
            stat = VISION_PANEL_PPM.stat()
            if (time.time() - stat.st_mtime) > 2.2:
                self._vision_photo_raw = None
                self._vision_photo = None
                self._vision_zoom_key = None
                return
            if stat.st_mtime != self._vision_mtime:
                if self._vision_photo_raw is not None:
                    try:
                        self._vision_photo_raw.configure(file=str(VISION_PANEL_PPM))
                    except Exception:
                        self._vision_photo_raw = tk.PhotoImage(file=str(VISION_PANEL_PPM))
                else:
                    self._vision_photo_raw = tk.PhotoImage(file=str(VISION_PANEL_PPM))
                self._vision_mtime = stat.st_mtime
                self._vision_zoom_key = None
        except Exception:
            self._vision_photo_raw = None
            self._vision_photo = None
            self._vision_zoom_key = None

    def _get_vision_photo(self, box_w: int, box_h: int):
        raw = self._vision_photo_raw
        if raw is None:
            return None
        rw = max(1, raw.width())
        rh = max(1, raw.height())
        if box_w >= rw * 3 and box_h >= rh * 3:
            scale_tag = (3, 1)
        elif box_w >= rw * 2 and box_h >= rh * 2:
            scale_tag = (2, 1)
        elif box_w >= int(rw * 1.5) and box_h >= int(rh * 1.5):
            scale_tag = (3, 2)
        else:
            scale_tag = (1, 1)
        key = (self._vision_mtime, scale_tag)
        if self._vision_zoom_key != key or self._vision_photo is None:
            zm, sub = scale_tag
            if zm == 1 and sub == 1:
                self._vision_photo = raw
            elif sub == 1:
                self._vision_photo = raw.zoom(zm, zm)
            else:
                self._vision_photo = raw.zoom(zm, zm).subsample(sub, sub)
            self._vision_zoom_key = key
        return self._vision_photo

    def _animate(self):
        self._pulse_phase = (self._pulse_phase + 0.28) % (2.0 * math.pi)
        self._refresh_vision_photo()
        self._redraw()
        self.root.after(330, self._animate)

    # ---------------- 矢量绘制原语 ----------------
    def _rr(self, x1, y1, x2, y2, r=14, **kw):
        pts = round_rect_points(x1, y1, x2, y2, r)
        return self.canvas.create_polygon(pts, smooth=True, splinesteps=8, **kw)

    def _register_btn(self, bid: str, x1: float, y1: float, x2: float, y2: float):
        self._hitboxes.append((bid, x1, y1, x2, y2))

    def _fs(self, pt: int) -> int:
        return max(8, int(round(pt * self._font_scale)))

    def _measure_ui(self, text: str, pt: int, bold: bool = True) -> int:
        self._font_meas.configure(
            family=FONT_UI,
            size=self._fs(pt),
            weight="bold" if bold else "normal",
        )
        return int(self._font_meas.measure(text))

    def _draw_pill(self, x1, y1, x2, y2, text, bg, border, fg, font_size=11, bold=True, dot_color=None):
        r = (y2 - y1) / 2.0
        self._rr(x1, y1, x2, y2, r=r, fill=bg, outline=border, width=1.4)
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        weight = "bold" if bold else "normal"
        f_sz = self._fs(font_size)
        if dot_color:
            pad_l = max(12.0, (y2 - y1) * 0.42)
            dx = x1 + pad_l
            dr = max(3.5, (y2 - y1) * 0.14)
            self.canvas.create_oval(dx - dr - 2, cy - dr - 2, dx + dr + 2, cy + dr + 2, fill=border, outline="")
            self.canvas.create_oval(dx - dr, cy - dr, dx + dr, cy + dr, fill=dot_color, outline="")
            self.canvas.create_text(
                dx + dr + 8, cy, text=text, fill=fg, anchor="w", font=(FONT_UI, f_sz, weight)
            )
        else:
            self.canvas.create_text(cx, cy, text=text, fill=fg, font=(FONT_UI, f_sz, weight))

    def _draw_progress_bar(self, x1, y1, x2, y2, ratio: float, fill_color: str, track="#121d33"):
        r = (y2 - y1) / 2.0
        self._rr(x1, y1, x2, y2, r=r, fill=track, outline="#1c2b48", width=1.0)
        clamped = max(0.0, min(1.0, ratio))
        fw = (x2 - x1) * clamped
        if fw >= (y2 - y1):
            self._rr(x1, y1, x1 + fw, y2, r=r, fill=fill_color, outline="")
        elif fw > 2:
            self.canvas.create_oval(x1, y1, x1 + (y2 - y1), y2, fill=fill_color, outline="")

    def _draw_led_tag(self, x: float, y: float, label: str, ok: bool, warn: bool = False):
        c = C_GREEN if ok else (C_AMBER if warn else C_RED)
        s = min(1.6, self._font_scale)
        r = 4.2 * s
        chip_w = max(56 * s, self._measure_ui(label, 10, bold=False) + r * 2 + 20 * s)
        ch = 11.5 * s
        self._rr(x, y - ch, x + chip_w, y + ch, r=6 * s, fill="#091223", outline="#1a2c4a" if ok else "#261b2a", width=1)
        lx = x + 8 * s
        self.canvas.create_oval(lx, y - r, lx + r * 2, y + r, fill=c, outline="")
        self.canvas.create_text(
            lx + r * 2 + 6 * s, y, text=label, fill=C_TEXT if ok else C_TEXT_SUB, anchor="w", font=(FONT_UI, self._fs(10), "bold" if ok else "normal")
        )

    # ---------------- 主绘制逻辑 ----------------
    def _redraw(self):
        cv = self.canvas
        cv.delete("all")
        self._hitboxes.clear()

        W = max(960, self._w)
        H = max(520, self._h)
        s_uni = max(1.0, min(1.95, min(W / 1024.0, H / 564.0)))
        self._font_scale = s_uni
        s_box = s_uni
        self._font_banner.configure(size=self._fs(12))
        self._font_sub.configure(size=self._fs(10))
        st = self.status
        pulse = 0.5 + 0.5 * math.sin(self._pulse_phase)

        # 1. 深空背景网格纹理（低饱和度科技质感）
        grid_step = int(round(52 * s_box))
        for gx in range(grid_step // 2, W, grid_step):
            cv.create_line(gx, 0, gx, H, fill="#091122", width=1)
        for gy in range(grid_step // 2, H, grid_step):
            cv.create_line(0, gy, W, gy, fill="#091122", width=1)
        # 顶部阵列装饰微光条
        cv.create_rectangle(0, 0, W, max(3, int(round(4 * s_box))), fill=self.self_color, outline="")

        pad = int(round(14 * s_box))
        gap = int(round(12 * s_box))
        # ==========================================================
        # BAND 1: 顶部状态栏 (按 s_box 自适应高度与动态测宽胶囊)
        # ==========================================================
        top_y1 = int(round(10 * s_box))
        top_y2 = top_y1 + int(round(56 * s_box))
        self._rr(pad, top_y1, W - pad, top_y2, r=int(round(14 * s_box)), fill=C_CARD, outline=C_BORDER_HI, width=1.4)

        # 阵营徽章（动态测宽，绝不截断）
        role_txt = f"⚔  {self.role_name}"
        badge_w = max(int(round(186 * s_box)), self._measure_ui(role_txt, 13, True) + int(round(36 * s_box)))
        badge_x1, badge_x2 = pad + int(round(10 * s_box)), pad + int(round(10 * s_box)) + badge_w
        b_pad_y = int(round(9 * s_box))
        self._rr(badge_x1, top_y1 + b_pad_y, badge_x2, top_y2 - b_pad_y, r=int(round(10 * s_box)), fill=self.self_bg, outline=self.self_color, width=1.8)
        cv.create_text(
            (badge_x1 + badge_x2) / 2,
            (top_y1 + top_y2) / 2,
            text=role_txt,
            fill=self.self_color,
            font=(FONT_UI, self._fs(13), "bold"),
        )

        # 主标题 + 运行模式副标
        standalone = bool(st and st.get("standalone"))
        map_free = bool(st and st.get("map_free"))
        top_h = top_y2 - top_y1
        title_x = badge_x2 + int(round(16 * s_box))
        cv.create_text(
            title_x,
            top_y1 + int(round(top_h * 0.36)),
            text="ALOHAMINI 端侧击剑博弈",
            fill=C_TEXT,
            anchor="w",
            font=(FONT_UI, self._fs(15), "bold"),
        )
        cv.create_text(
            title_x,
            top_y1 + int(round(top_h * 0.74)),
            text=(
                "PURE-LIDAR DUEL · 雷达自主博弈（一键同步起停 · 6层安全盾）"
                if standalone
                else (
                    "MAP-FREE OPEN DUEL · 免建图开放场地 · 5GHz 直连同步"
                    if map_free
                    else "ONBOARD AUTONOMOUS DUEL · 零路由独立直连"
                )
            ),
            fill=C_TEXT_SUB,
            anchor="w",
            font=(FONT_MONO, self._fs(9), "bold"),
        )

        # 右侧：全屏按钮 + 状态胶囊 + 车距胶囊（全部动态测宽，绝不重叠/截断）
        p_pad_y = int(round(10 * s_box))
        fs_txt = "退出全屏" if self.fullscreen else "⛶ 全屏"
        fs_w = max(int(round(80 * s_box)), self._measure_ui(fs_txt, 10, True) + int(round(28 * s_box)))
        fs_x2 = W - pad - int(round(10 * s_box))
        fs_x1 = fs_x2 - fs_w
        fs_pressed = self._pressed_id == "fullscreen"
        self._draw_pill(
            fs_x1, top_y1 + p_pad_y, fs_x2, top_y2 - p_pad_y,
            fs_txt,
            bg="#1e293b" if fs_pressed else "#132038",
            border=C_BORDER_HI,
            fg=C_TEXT,
            font_size=10,
        )
        self._register_btn("fullscreen", fs_x1, top_y1 + b_pad_y, fs_x2, top_y2 - b_pad_y)

        # 状态胶囊（无网模式显示雷达锁定状态，联机模式显示 Wi-Fi 直连）
        if st is None:
            w_txt = "引擎离线 · 待拉起服务"
            w_dot, w_fg, w_bg, w_bd = C_RED, "#fca5a5", "#311018", "#7f1d1d"
        elif standalone:
            if st.get("opp_detected"):
                hits = int(st.get("opp_hits", 0))
                w_txt = f"免联网 · 雷达锁敌({hits}点)"
                w_dot = C_GREEN if pulse > 0.25 else "#86efac"
                w_fg, w_bg, w_bd = "#86efac", "#062c1e", "#15803d"
            else:
                w_txt = "免联网 · 雷达搜寻中"
                w_dot = C_AMBER if pulse > 0.4 else "#78350f"
                w_fg, w_bg, w_bd = "#fcd34d", "#2d1d06", "#b45309"
        elif st.get("peer_connected"):
            ip_s = st.get("peer_ip") or self.cfg.get("DEFAULT_PEER_IP", "")
            w_txt = f"直连在线 · {ip_s}"
            w_dot = C_GREEN if pulse > 0.25 else "#86efac"
            w_fg, w_bg, w_bd = "#86efac", "#062c1e", "#15803d"
        else:
            ip_s = st.get("peer_ip") or "搜索中"
            w_txt = f"搜索对端 · {ip_s}"
            w_dot = C_AMBER if pulse > 0.4 else "#78350f"
            w_fg, w_bg, w_bd = "#fcd34d", "#2d1d06", "#b45309"

        wifi_w = max(int(round(206 * s_box)), self._measure_ui(w_txt, 11, True) + int(round(48 * s_box)))
        wifi_x2 = fs_x1 - int(round(10 * s_box))
        wifi_x1 = wifi_x2 - wifi_w
        self._draw_pill(
            wifi_x1, top_y1 + p_pad_y, wifi_x2, top_y2 - p_pad_y,
            w_txt, bg=w_bg, border=w_bd, fg=w_fg, font_size=11, dot_color=w_dot,
        )

        # 车距胶囊
        dist_m = st.get("dist_m") if st else None
        d_txt = f"车距 {dist_m:.2f}m" if isinstance(dist_m, (int, float)) else "车距 --"
        d_fg = C_TEAM_A if isinstance(dist_m, (int, float)) else C_TEXT_DIM
        dist_w = max(int(round(116 * s_box)), self._measure_ui(d_txt, 11, True) + int(round(32 * s_box)))
        dist_x2 = wifi_x1 - int(round(10 * s_box))
        dist_x1 = dist_x2 - dist_w
        self._draw_pill(
            dist_x1, top_y1 + p_pad_y, dist_x2, top_y2 - p_pad_y,
            d_txt, bg="#0b1528", border=C_BORDER_HI, fg=d_fg, font_size=11,
        )

        # ==========================================================
        # BAND 2: 中部三栏遥测与电竞比分板 (1024x564 基准 h=184)
        # ==========================================================
        mid_y1 = top_y2 + gap
        mid_y2 = mid_y1 + int(round(184 * s_box))
        usable_w = W - pad * 2 - gap * 2
        side_w = int(usable_w * 0.29)
        center_w = usable_w - side_w * 2

        lx1, lx2 = pad, pad + side_w
        cx1, cx2 = lx2 + gap, lx2 + gap + center_w
        rx1, rx2 = cx2 + gap, W - pad

        fit_lbl = "雷达锁敌" if map_free else "雷达定位拟合"
        hb_lbl = "雷达" if map_free else "心跳"
        self._draw_robot_card(
            lx1, mid_y1, lx2, mid_y2,
            title=f"本机 · {self.self_tag}",
            accent=self.self_color,
            accent_bg=self.self_bg,
            online=(st is not None and bool(st.get("bridge_ok"))),
            ready=(st is not None and bool(st.get("local_ready"))),
            fit_pct=float(st.get("fit_pct", 0.0)) if st else 0.0,
            volt=float(st.get("battery_v", 0.0)) if st else 0.0,
            leds=[
                ("桥接", bool(st and st.get("bridge_ok"))),
                (hb_lbl, bool(st and st.get("duel_base_online"))),
                ("使能", bool(st and st.get("motion_enabled"))),
            ],
            is_offline=(st is None),
            is_peer=False,
            fit_label=fit_lbl,
        )

        self._draw_scoreboard_card(cx1, mid_y1, cx2, mid_y2, st, pulse)

        if standalone:
            self._draw_lidar_target_card(rx1, mid_y1, rx2, mid_y2, st)
        else:
            self._draw_robot_card(
                rx1, mid_y1, rx2, mid_y2,
                title=f"对手 · {self.peer_tag}",
                accent=self.peer_color,
                accent_bg=self.peer_bg,
                online=(st is not None and bool(st.get("peer_connected"))),
                ready=(st is not None and bool(st.get("peer_ready"))),
                fit_pct=float(st.get("peer_fit_pct", 0.0)) if st else 0.0,
                volt=float(st.get("peer_battery_v", 0.0)) if st else 0.0,
                leds=[
                    ("对端", bool(st and st.get("peer_connected"))),
                    ("桥接", bool(st and st.get("peer_bridge_ok"))),
                    (hb_lbl, bool(st and st.get("peer_duel_online"))),
                ],
                is_offline=(st is None or not st.get("peer_connected")),
                is_peer=True,
                fit_label=fit_lbl,
            )

        # ==========================================================
        # BAND 3: 三栏主控区（开始博弈 | 实时前置视觉 HUD | 急停）
        # ==========================================================
        dock_h = int(round(58 * s_box))
        btn_y1 = mid_y2 + gap
        btn_y2 = H - dock_h - gap - int(round(10 * s_box))
        avail_w = W - pad * 2 - gap * 2
        start_w = int(avail_w * 0.34)
        vis_w = int(avail_w * 0.39)
        s_x1, s_x2 = pad, pad + start_w
        vx1, vx2 = s_x2 + gap, s_x2 + gap + vis_w
        e_x1, e_x2 = vx2 + gap, W - pad

        self._draw_start_button(s_x1, btn_y1, s_x2, btn_y2, st, pulse)
        self._draw_vision_card(vx1, btn_y1, vx2, btn_y2, st, pulse)
        self._draw_estop_button(e_x1, btn_y1, e_x2, btn_y2, st, pulse)

        # ==========================================================
        # BAND 4: 底部功能控制坞（全部按文案动态测宽，绝不挤压截断）
        # ==========================================================
        dy1, dy2 = H - dock_h - int(round(10 * s_box)), H - int(round(10 * s_box))
        self._rr(pad, dy1, W - pad, dy2, r=int(round(14 * s_box)), fill=C_CARD, outline=C_BORDER_HI, width=1.4)
        d_pad_x = int(round(10 * s_box))
        d_pad_y = int(round(9 * s_box))
        d_gap = int(round(10 * s_box))

        # 按钮 1：自动重定位 / 锁定对手
        reloc_lbl = "◎ 锁定对手" if map_free else "◎ 自动重定位"
        b1_w = max(int(round(138 * s_box)), self._measure_ui(reloc_lbl, 12, True) + int(round(28 * s_box)))
        b1_x1, b1_x2 = pad + d_pad_x, pad + d_pad_x + b1_w
        self._draw_dock_btn("reloc", b1_x1, dy1 + d_pad_y, b1_x2, dy2 - d_pad_y, reloc_lbl, "#0369a1", "#38bdf8")

        # 按钮 2：拉起/自愈服务
        boot_txt = "↻ 启动中..." if self.busy_stack else "↻ 拉起/自愈服务"
        b2_w = max(int(round(160 * s_box)), self._measure_ui(boot_txt, 12, True) + int(round(28 * s_box)))
        b2_x1, b2_x2 = b1_x2 + d_gap, b1_x2 + d_gap + b2_w
        self._draw_dock_btn("boot", b2_x1, dy1 + d_pad_y, b2_x2, dy2 - d_pad_y, boot_txt, "#26354d", "#64748b")

        # 开关 3：iOS 风格滑动开关（双臂挥剑）
        sw_lbl_w = max(self._measure_ui("双臂挥剑", 12, True), self._measure_ui("仅底盘", 12, True))
        sw_w = max(int(round(148 * s_box)), int(round(78 * s_box)) + sw_lbl_w)
        sw_x1 = b2_x2 + d_gap
        sw_x2 = sw_x1 + sw_w
        self._draw_arms_switch(sw_x1, dy1 + d_pad_y, sw_x2, dy2 - d_pad_y)

        # 按钮 4：展厅无人值守自动循环开关
        lp_txt = "⇄ 自动循环: 开" if self.auto_loop_enabled else "⇄ 自动循环: 关"
        lp_w = max(int(round(144 * s_box)), self._measure_ui(lp_txt, 11, True) + int(round(26 * s_box)))
        lp_x1 = sw_x2 + d_gap
        lp_x2 = lp_x1 + lp_w
        self._draw_auto_loop_btn(lp_x1, dy1 + d_pad_y, lp_x2, dy2 - d_pad_y)

        # 右侧：实时事件跑马灯胶囊
        ev_x1 = lp_x2 + d_gap
        ev_x2 = W - pad - d_pad_x
        self._rr(ev_x1, dy1 + d_pad_y, ev_x2, dy2 - d_pad_y, r=int(round(10 * s_box)), fill="#070c17", outline="#1b2a46", width=1.2)
        ev_cy = (dy1 + dy2) / 2.0
        dot_r = max(3.5, 3.8 * s_box)
        cv.create_oval(ev_x1 + int(round(14 * s_box)) - dot_r, ev_cy - dot_r, ev_x1 + int(round(14 * s_box)) + dot_r, ev_cy + dot_r, fill=self.self_color, outline="")

        now = time.monotonic()
        if now < self.local_event_until:
            ev_text = _safe_tk_text(self.local_event)
        elif st and st.get("last_event"):
            ev_text = _safe_tk_text(str(st["last_event"]))
        else:
            ev_text = _safe_tk_text(self.local_event)
        max_ev_w = max(80, int(ev_x2 - ev_x1 - int(round(44 * s_box))))
        if self._measure_ui(ev_text, 11, False) > max_ev_w:
            while len(ev_text) > 8 and self._measure_ui(ev_text + "…", 11, False) > max_ev_w:
                ev_text = ev_text[:-1]
            ev_text += "…"
        cv.create_text(
            ev_x1 + int(round(28 * s_box)), ev_cy, text=ev_text, fill="#e2e8f0", anchor="w", font=(FONT_UI, self._fs(11))
        )

        # 全屏声光交互高亮外框与浮标
        if now < self._flash_until:
            cv.create_rectangle(3, 3, W - 3, H - 3, outline=self._flash_color, width=max(5, int(round(5 * s_box))))
            if self._flash_text:
                fw = min(W - pad * 4, max(int(round(240 * s_box)), self._measure_ui(self._flash_text, 14, True) + int(round(68 * s_box))))
                fy1 = int(round(14 * s_box))
                fy2 = fy1 + int(round(44 * s_box))
                self._draw_pill(
                    W / 2 - fw / 2, fy1, W / 2 + fw / 2, fy2,
                    self._flash_text, "#07111f", self._flash_color, self._flash_color,
                    font_size=14, dot_color=self._flash_color,
                )

    def _draw_robot_card(
        self, x1, y1, x2, y2, *,
        title: str, accent: str, accent_bg: str,
        online: bool, ready: bool, fit_pct: float, volt: float,
        leds: list[tuple[str, bool]], is_offline: bool, is_peer: bool,
        fit_label: str = "雷达定位拟合",
    ):
        cv = self.canvas
        ry = (y2 - y1) / 180.0
        s_box = self._font_scale
        px = int(round(16 * min(1.3, s_box)))
        bd = accent if ready else C_BORDER_HI
        self._rr(x1, y1 + 3, x2, y2 + 3, r=int(round(16 * min(1.4, s_box))), fill="#03060f", outline="")
        self._rr(x1, y1, x2, y2, r=int(round(16 * min(1.4, s_box))), fill=C_CARD, outline=bd, width=1.8 if ready else 1.3)
        # 顶部精致色条
        self._rr(x1 + px, y1 + 1, x2 - px, y1 + max(4, int(round(4 * ry))), r=2, fill=accent, outline="")

        # 标题 + 动态测宽状态徽章
        cv.create_text(x1 + px, y1 + 26 * ry, text=title, fill=accent, anchor="w", font=(FONT_UI, self._fs(14), "bold"))
        if ready:
            b_txt, b_bg, b_bd, b_fg = ("★ 已点开始" if is_peer else "✓ 已就绪"), "#052e16", C_GREEN, "#86efac"
        elif is_offline:
            b_txt, b_bg, b_bd, b_fg = "未连接", "#2b1016", C_RED, "#fca5a5"
        else:
            b_txt, b_bg, b_bd, b_fg = "在线待机", accent_bg, accent, accent
        b_w = max(int(round(94 * s_box)), self._measure_ui(b_txt, 10, True) + int(round(26 * s_box)))
        self._draw_pill(x2 - int(round(12 * s_box)) - b_w, y1 + 13 * ry, x2 - int(round(12 * s_box)), y1 + 39 * ry, b_txt, b_bg, b_bd, b_fg, font_size=10)

        # 定位拟合度 / 锁敌行
        cv.create_text(x1 + px, y1 + 59 * ry, text=fit_label, fill=C_TEXT_SUB, anchor="w", font=(FONT_UI, self._fs(10), "bold"))
        fit_color = C_GREEN if fit_pct >= 85.0 else (C_AMBER if fit_pct >= 65.0 else C_RED)
        fit_str = f"{fit_pct:.0f}%" if not is_offline else "--"
        cv.create_text(
            x2 - px, y1 + 59 * ry, text=fit_str, fill=fit_color if not is_offline else C_TEXT_DIM,
            anchor="e", font=(FONT_MONO, self._fs(15), "bold"),
        )
        self._draw_progress_bar(x1 + px, y1 + 73 * ry, x2 - px, y1 + 84 * ry, (fit_pct / 100.0) if not is_offline else 0.0, fit_color)

        # 电池电压行
        cv.create_text(x1 + px, y1 + 106 * ry, text="电池电压", fill=C_TEXT_SUB, anchor="w", font=(FONT_UI, self._fs(10), "bold"))
        low_batt = (not is_offline) and 0.5 < volt < 11.2
        v_color = C_RED if low_batt else (C_GREEN if volt >= 11.5 else C_AMBER)
        v_str = f"{volt:.1f} V" + (" 低电" if low_batt else "") if (not is_offline and volt > 0.5) else "-- V"
        cv.create_text(
            x2 - px, y1 + 106 * ry, text=v_str, fill=v_color if (not is_offline and volt > 0.5) else C_TEXT_DIM,
            anchor="e", font=(FONT_MONO, self._fs(14), "bold"),
        )
        # 3S 锂电映射区间：10.5V (0%) -> 12.6V (100%)
        v_ratio = (volt - 10.5) / (12.6 - 10.5) if (not is_offline and volt > 0.5) else 0.0
        self._draw_progress_bar(x1 + px, y1 + 120 * ry, x2 - px, y1 + 131 * ry, v_ratio, v_color)

        # 底部 3 颗系统 LED 指示灯
        cv.create_line(x1 + px, y1 + 144 * ry, x2 - px, y1 + 144 * ry, fill="#182640", width=1)
        step = (x2 - x1 - px * 2) / 3.0
        for idx, (lbl, ok) in enumerate(leds):
            self._draw_led_tag(x1 + px + idx * step, y1 + 162 * ry, lbl, ok)

    def _draw_lidar_target_card(self, x1, y1, x2, y2, st: dict | None):
        cv = self.canvas
        ry = (y2 - y1) / 180.0
        s_box = self._font_scale
        px = int(round(16 * min(1.3, s_box)))
        opp_ok = bool(st and st.get("opp_detected"))
        hits = int(st.get("opp_hits", 0)) if st else 0
        vc = float(st.get("opp_v_close", 0.0)) if st else 0.0
        dist = st.get("dist_m") if st else None
        in_danger = opp_ok and (vc > 0.09 or (isinstance(dist, (int, float)) and dist < 1.10))

        bd = C_ORANGE if in_danger else (self.peer_color if opp_ok else C_BORDER_HI)
        self._rr(x1, y1 + 3, x2, y2 + 3, r=int(round(16 * min(1.4, s_box))), fill="#03060f", outline="")
        self._rr(x1, y1, x2, y2, r=int(round(16 * min(1.4, s_box))), fill=C_CARD, outline=bd, width=1.8 if opp_ok else 1.3)
        self._rr(x1 + px, y1 + 1, x2 - px, y1 + max(4, int(round(4 * ry))), r=2, fill=self.peer_color, outline="")

        cv.create_text(x1 + px, y1 + 26 * ry, text="雷达目标追踪", fill=self.peer_color, anchor="w", font=(FONT_UI, self._fs(14), "bold"))
        if in_danger:
            b_txt, b_bg, b_bd, b_fg = "⚡ 逼近来袭", "#431407", C_ORANGE, "#fdba74"
        elif opp_ok:
            b_txt, b_bg, b_bd, b_fg = "◎ 已锁定", "#052e16", C_GREEN, "#86efac"
        else:
            b_txt, b_bg, b_bd, b_fg = "搜寻中", "#2d1d06", C_AMBER, "#fcd34d"
        b_w = max(int(round(94 * s_box)), self._measure_ui(b_txt, 10, True) + int(round(26 * s_box)))
        self._draw_pill(x2 - int(round(12 * s_box)) - b_w, y1 + 13 * ry, x2 - int(round(12 * s_box)), y1 + 39 * ry, b_txt, b_bg, b_bd, b_fg, font_size=10)

        # 激光回波点云强度
        cv.create_text(x1 + px, y1 + 59 * ry, text="目标激光回波", fill=C_TEXT_SUB, anchor="w", font=(FONT_UI, self._fs(10), "bold"))
        h_col = C_GREEN if hits >= 10 else (C_AMBER if hits >= 4 else C_TEXT_DIM)
        cv.create_text(x2 - px, y1 + 59 * ry, text=f"{hits} 点" if opp_ok else "--", fill=h_col, anchor="e", font=(FONT_MONO, self._fs(14), "bold"))
        self._draw_progress_bar(x1 + px, y1 + 73 * ry, x2 - px, y1 + 84 * ry, min(1.0, hits / 25.0) if opp_ok else 0.0, h_col)

        # 相对逼近速度
        cv.create_text(x1 + px, y1 + 106 * ry, text="对手逼近速度", fill=C_TEXT_SUB, anchor="w", font=(FONT_UI, self._fs(10), "bold"))
        v_col = C_ORANGE if vc > 0.09 else (C_CYAN if opp_ok else C_TEXT_DIM)
        v_txt = f"{vc:+.2f} m/s" if opp_ok else "--"
        cv.create_text(x2 - px, y1 + 106 * ry, text=v_txt, fill=v_col, anchor="e", font=(FONT_MONO, self._fs(13), "bold"))
        self._draw_progress_bar(x1 + px, y1 + 120 * ry, x2 - px, y1 + 131 * ry, min(1.0, max(0.0, (vc + 0.25) / 0.50)) if opp_ok else 0.0, v_col)

        # 底部 3 颗无网安全保护 LED
        cv.create_line(x1 + px, y1 + 144 * ry, x2 - px, y1 + 144 * ry, fill="#182640", width=1)
        leds = [("锁敌", opp_ok), ("硬防撞", True), ("围栏", bool(st and st.get("duel_base_online")))]
        step = (x2 - x1 - px * 2) / 3.0
        for idx, (lbl, ok) in enumerate(leds):
            self._draw_led_tag(x1 + px + idx * step, y1 + 162 * ry, lbl, ok)

    def _draw_scoreboard_card(self, x1, y1, x2, y2, st: dict | None, pulse: float):
        cv = self.canvas
        ry = (y2 - y1) / 180.0
        rx = min(2.15, (x2 - x1) / 360.0)
        s_box = self._font_scale
        phase = st.get("phase", "OFFLINE") if st else "OFFLINE"
        p_zh, p_col, p_bg = PHASE_META.get(phase, (phase, C_TEXT_SUB, "#1e293b"))
        if phase == "COUNTDOWN" and st:
            p_zh = f"同步倒计时 {st.get('countdown_s', 0.0):.1f}s"

        glow_bd = p_col if phase in ("FIGHTING", "RAISING", "CELEBRATING", "COUNTDOWN", "ESTOP", "READY_WAIT") else C_BORDER_HI
        self._rr(x1, y1 + 3, x2, y2 + 3, r=int(round(16 * min(1.4, s_box))), fill="#03060f", outline="")
        self._rr(x1, y1, x2, y2, r=int(round(16 * min(1.4, s_box))), fill=C_CARD_ALT, outline=glow_bd, width=2.0 if phase in ("FIGHTING", "RAISING", "CELEBRATING", "COUNTDOWN", "ESTOP") else 1.4)
        self._rr(x1 + 24, y1 + 1, x2 - 24, y1 + max(4, int(round(4 * ry))), r=2, fill=p_col, outline="")

        cx = (x1 + x2) / 2.0

        # 顶部阶段状态胶囊（按实际渲染字体宽度自适应，防止不同 DPI 截断）
        c_state = COMBAT_ZH.get(str(st.get("combat_state", "idle")).lower(), st.get("combat_state", "")) if st else ""
        banner_txt = f"{p_zh} · {c_state}" if (phase == "FIGHTING" and c_state) else p_zh
        b_meas = self._font_banner.measure(banner_txt)
        bw = min(x2 - x1 - 24, max(156 * s_box, b_meas + int(round(52 * min(1.3, s_box)))))
        dot_c = p_col if (pulse > 0.35 or phase == "IDLE") else "#1e293b"
        self._draw_pill(cx - bw / 2, y1 + 11 * ry, cx + bw / 2, y1 + 40 * ry, banner_txt, p_bg, p_col, p_col, font_size=12, dot_color=dot_c)

        # 超大电竞比分数字（双阵营计分底座卡片）
        standalone = bool(st and st.get("standalone"))
        sc = st.get("scores", {}) if st else {}
        if standalone:
            sa = int(st.get("sa_attack_count", 0)) if st else 0
            sb = int(st.get("sa_block_count", 0)) if st else 0
            l_name, l_sub, r_name, r_sub = "进攻", "ATTACK", "盾挡", "BLOCK"
        else:
            sa = int(sc.get("sword_a", 0))
            sb = int(sc.get("shield_b", 0))
            l_name, l_sub, r_name, r_sub = "A 车", "BLUE", "B 车", "VIOLET"
        sy = y1 + 80 * ry

        # 左右计分底座卡片
        ped_w = 56 * rx
        ped_h = 28 * ry
        self._rr(cx - 46 * rx - ped_w / 2, sy - ped_h, cx - 46 * rx + ped_w / 2, sy + ped_h, r=10, fill="#081020", outline="#1d3557", width=1.2)
        self._rr(cx + 46 * rx - ped_w / 2, sy - ped_h, cx + 46 * rx + ped_w / 2, sy + ped_h, r=10, fill="#081020", outline="#322057", width=1.2)

        # 左侧标签与数字
        cv.create_text(cx - 114 * rx, sy - 6 * ry, text=l_name, fill=C_TEAM_A, font=(FONT_UI, self._fs(13), "bold"))
        cv.create_text(cx - 114 * rx, sy + 14 * ry, text=l_sub, fill="#38bdf8", font=(FONT_MONO, self._fs(8), "bold"))
        cv.create_text(cx - 46 * rx, sy - 1 * ry, text=str(sa), fill=C_TEXT, font=(FONT_MONO, self._fs(34), "bold"))
        cv.create_rectangle(cx - 66 * rx, sy + 23 * ry, cx - 26 * rx, sy + 27 * ry, fill=C_TEAM_A, outline="")

        # 中央冒号
        cv.create_text(cx, sy - 2 * ry, text=":", fill=C_TEXT_DIM, font=(FONT_MONO, self._fs(26), "bold"))

        # 右侧数字与标签
        cv.create_text(cx + 46 * rx, sy - 1 * ry, text=str(sb), fill=C_TEXT, font=(FONT_MONO, self._fs(34), "bold"))
        cv.create_rectangle(cx + 26 * rx, sy + 23 * ry, cx + 66 * rx, sy + 27 * ry, fill=C_TEAM_B, outline="")
        cv.create_text(cx + 114 * rx, sy - 6 * ry, text=r_name, fill=C_TEAM_B, font=(FONT_UI, self._fs(13), "bold"))
        cv.create_text(cx + 114 * rx, sy + 14 * ry, text=r_sub, fill="#c084fc", font=(FONT_MONO, self._fs(8), "bold"))

        # 回合分段进度胶囊（第 X / 8 回合）
        clashes = int(st.get("clash_count", 0)) if st else 0
        target = max(1, int(st.get("target_clashes", 8))) if st else 8
        round_txt = f"交锋回合  {clashes} / {target}"
        cv.create_text(
            x1 + 18, y1 + 126 * ry,
            text=round_txt,
            fill=C_TEXT_SUB, anchor="w", font=(FONT_UI, self._fs(10), "bold"),
        )
        pips_x1 = max(x1 + int(round(136 * s_box)), x1 + 28 + self._measure_ui(round_txt, 10, True))
        pips_x2 = x2 - 18
        if target > 12:
            self._draw_progress_bar(pips_x1, y1 + 121 * ry, pips_x2, y1 + 132 * ry, clashes / target, C_CYAN)
        else:
            pip_gap = max(5, int(round(5 * min(1.4, s_box))))
            pip_w = max(8.0, (pips_x2 - pips_x1 - pip_gap * (target - 1)) / target)
            for i in range(target):
                px1 = pips_x1 + i * (pip_w + pip_gap)
                px2 = px1 + pip_w
                filled = i < clashes
                self._rr(
                    px1, y1 + 121 * ry, px2, y1 + 132 * ry, r=4,
                    fill=(C_CYAN if filled else "#162238"),
                    outline=(C_TEAM_A if filled else "#233554"),
                    width=1,
                )

        # 底部 1D 战术车距条（直观展示 A <-> B 交战距离）
        dist = st.get("dist_m") if st else None
        bar_x1, bar_x2 = x1 + 18, x2 - 18
        bar_y = y1 + 151 * ry
        bar_half = max(5, int(round(5 * min(1.3, ry))))
        self._rr(bar_x1, bar_y - bar_half, bar_x2, bar_y + bar_half, r=bar_half, fill="#0b1324", outline="#1b2c4a", width=1)
        def _map_d(d_val: float) -> float:
            ratio = max(0.0, min(1.0, (d_val - 0.6) / (2.4 - 0.6)))
            return bar_x1 + ratio * (bar_x2 - bar_x1)

        zx1, zx2 = _map_d(0.95), _map_d(1.25)
        self._rr(zx1, bar_y - bar_half + 1, zx2, bar_y + bar_half - 1, r=max(3, bar_half - 1), fill="#0c3a2d", outline="")
        if isinstance(dist, (int, float)):
            mx = _map_d(dist)
            mc = C_GREEN if 0.95 <= dist <= 1.25 else (C_RED if dist < 0.90 else C_AMBER)
            mr = max(6, int(round(6.5 * min(1.3, ry))))
            cv.create_oval(mx - mr, bar_y - mr, mx + mr, bar_y + mr, fill=mc, outline=C_TEXT, width=1.8)
        cv.create_text(bar_x1 + 2, bar_y + 14 * ry, text="近距 0.6m", fill=C_TEXT_DIM, anchor="w", font=(FONT_UI, self._fs(8)))
        cv.create_text((zx1 + zx2) / 2, bar_y + 14 * ry, text="交锋甜区", fill="#34d399", font=(FONT_UI, self._fs(8), "bold"))
        cv.create_text(bar_x2 - 2, bar_y + 14 * ry, text="远距 2.4m", fill=C_TEXT_DIM, anchor="e", font=(FONT_UI, self._fs(8)))

    def _draw_start_button(self, x1, y1, x2, y2, st: dict | None, pulse: float):
        cv = self.canvas
        pressed = self._pressed_id == "start"
        dy = 3 if pressed else 0

        if st is None:
            fill, hi, bd = (C_BLUE_DEEP, "#60a5fa", "#93c5fd")
            icon, headline = "⚡", "一键拉起底层服务"
            sub = "自动启动 Host + 激光雷达 + 端侧控制栈"
        elif not st.get("bridge_ok", False):
            fill, hi, bd = (C_BLUE_DEEP, "#60a5fa", "#93c5fd")
            icon, headline = "↻", "硬件桥接离线 · 点我一键自愈"
            sub = "检测到 Host 断开（或低电保护），点击自动重启恢复"
        else:
            phase = st.get("phase", "IDLE")
            p_ready = bool(st.get("peer_ready"))
            sc = st.get("scores", {})
            if phase == "READY_WAIT":
                fill, hi, bd = (C_AMBER_DEEP, "#fbbf24", "#fde68a")
                icon, headline = "◎", "本机已就绪 · 等待对手"
                sub = "等待对方点击「开始博弈」 · 再次点击可取消"
            elif phase == "LOCALIZING":
                fill, hi, bd = (C_AMBER_DEEP, "#fbbf24", "#fde68a")
                icon, headline = "◎", "正在 360° 全图重定位..."
                sub = "请保持两车静止约 2 秒 · 点击可取消"
            elif phase == "COUNTDOWN":
                cd = float(st.get("countdown_s", 0.0))
                fill, hi, bd = (C_ORANGE_DEEP, "#fb923c", "#fed7aa")
                icon, headline = "◉", f"同步开战倒计时  {cd:.1f}s"
                sub = (
                    "请保持周边 1.5m 空旷安全区 · 点击可取消"
                    if st.get("map_free")
                    else "请退至围栏外安全区 · 点击可取消倒计时"
                )
            elif phase in ("ARMING", "RAISING", "FIGHTING", "CELEBRATING", "STOWING"):
                fill, hi, bd = (C_CYAN_DEEP, "#38bdf8", "#7dd3fc")
                if phase == "RAISING":
                    icon, headline = "⚔", "亮剑敬礼中 · 准备入架"
                    sub = "双车面对面行击剑敬礼，即将入架激战 · 点击亦可急停"
                elif phase == "CELEBRATING":
                    icon, headline = "★", f"赛末庆祝致意   A {sc.get('sword_a', 0)} : {sc.get('shield_b', 0)} B"
                    sub = "胜者高举长剑庆祝 · 败者收剑致意 · 点击亦可急停"
                elif st.get("standalone"):
                    icon, headline = "⚔", f"无网自主激战 · 第 {st.get('clash_count', 0)}/{st.get('target_clashes', 8)} 回合"
                    sub = "纯激光雷达实时锁敌与举盾防反中 · 点击亦可急停"
                else:
                    icon, headline = "⚔", f"博弈进行中   A {sc.get('sword_a', 0)} : {sc.get('shield_b', 0)} B"
                    sub = "双车自主交锋中 · 点击此按钮亦可立即急停"
            elif phase == "FINISHED" and st.get("auto_loop_enabled"):
                rem_s = float(st.get("auto_loop_rem_s", 0.0) or 0.0)
                w_reason = _safe_tk_text(str(st.get("auto_loop_wait_reason", "") or ""))
                fill, hi, bd = ("#064e3b", "#34d399", "#6ee7b7")
                if rem_s > 0.0:
                    icon, headline = "⇄", f"散热休息  {int(math.ceil(rem_s))}s  后自动下一局"
                    sub = "自动循环已开启（电池 < 10.8V 自动休眠） · 点击可立即开战"
                elif w_reason:
                    icon, headline = "⇄", "自动循环等待安全条件..."
                    sub = w_reason
                else:
                    icon, headline = "⇄", "展厅自动循环就绪"
                    sub = "即将检查安全间距后自动开下一局 · 点击可立即开战"
            else:
                fill, hi, bd = (C_GREEN_DEEP, "#34d399", "#6ee7b7")
                if st.get("standalone"):
                    icon, headline = "▶", "一键双车同步开战"
                    sub = "点任意一屏即可双车 3 秒同步开战 · 任意一停双车秒停"
                else:
                    icon, headline = "▶", "开始击剑博弈"
                    sub = (
                        "★ 对手已就绪！点击立刻进入 3 秒同步倒计时"
                        if p_ready
                        else (
                            "两车面对面摆放后点击准备，双方确认即刻开战"
                            if st.get("map_free")
                            else "点击准备，两台机器都点击后 3 秒同步开战"
                        )
                    )

        if pressed:
            fill = "#0f172a"

        s_box = self._font_scale
        r_btn = int(round(22 * min(1.3, s_box)))
        # 底部立体投影
        self._rr(x1, y1 + 5, x2, y2 + 5, r=r_btn, fill="#02050c", outline="")
        # 按钮主体
        self._rr(x1, y1 + dy, x2, y2 + dy, r=r_btn, fill=fill, outline=bd, width=2.4 if (not pressed and pulse > 0.5) else 1.8)
        # 内层科技描边 + 顶部高光玻璃带
        self._rr(x1 + 8, y1 + dy + 8, x2 - 8, y2 + dy - 8, r=max(10, r_btn - 6), fill="", outline=hi, width=1.0)
        self._rr(x1 + 18, y1 + dy + 6, x2 - 18, y1 + dy + max(10, int(round(11 * s_box))), r=5, fill=hi, outline="")

        # 四角科技瞄准折线
        m_c, L_c = int(round(16 * min(1.3, s_box))), int(round(16 * min(1.3, s_box)))
        for (px, py, sx, sy) in [
            (x1 + m_c, y1 + dy + m_c, 1, 1),
            (x2 - m_c, y1 + dy + m_c, -1, 1),
            (x1 + m_c, y2 + dy - m_c, 1, -1),
            (x2 - m_c, y2 + dy - m_c, -1, -1),
        ]:
            cv.create_line(px, py, px + sx * L_c, py, fill=bd, width=2)
            cv.create_line(px, py, px, py + sy * L_c, fill=bd, width=2)

        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0 + dy

        cv.create_text(cx, cy - 22 * s_box, text=f"{icon}  {headline}", fill=C_TEXT, font=(FONT_UI, self._fs(21), "bold"))
        # 子说明深色半透底条（动态测宽并确保不溢出）
        max_sub_w = max(160, int(x2 - x1 - int(round(48 * s_box))))
        sub_disp = sub
        if self._font_sub.measure(sub_disp) > max_sub_w:
            while len(sub_disp) > 10 and self._font_sub.measure(sub_disp + "…") > max_sub_w:
                sub_disp = sub_disp[:-1]
            sub_disp += "…"
        s_meas = self._font_sub.measure(sub_disp)
        sub_w = min(x2 - x1 - int(round(28 * s_box)), max(int(round(210 * s_box)), s_meas + int(round(32 * s_box))))
        self._rr(cx - sub_w / 2, cy + 16 * s_box, cx + sub_w / 2, cy + 48 * s_box, r=int(round(12 * min(1.3, s_box))), fill="#06121f", outline=hi, width=1.0)
        cv.create_text(cx, cy + 32 * s_box, text=sub_disp, fill="#f1f5f9", font=(FONT_UI, self._fs(10), "bold"))

        self._register_btn("start", x1, y1, x2, y2)

    def _draw_vision_card(self, x1, y1, x2, y2, st: dict | None, pulse: float):
        cv = self.canvas
        s_box = self._font_scale
        v_on = bool(st and st.get("vision_online"))
        v_fps = float(st.get("vision_fps", 0.0) or 0.0) if st else 0.0
        thr_key = str(st.get("vision_threat", "NONE") or "NONE") if st else "NONE"
        open_key = str(st.get("vision_open_side", "NONE") or "NONE") if st else "NONE"
        v_hit = bool(st and st.get("vision_contact"))
        v_bd = str(st.get("vision_backend", "") or "").upper() if st else ""
        tempo = str(st.get("tempo_mode", "均势博弈") or "均势博弈") if st else "待机"

        bd = C_GREEN if v_hit else (C_CYAN if (v_on and thr_key != "NONE") else (C_BORDER_HI if v_on else C_BORDER))
        r_card = int(round(18 * min(1.3, s_box)))
        self._rr(x1, y1 + 4, x2, y2 + 4, r=r_card, fill="#02050c", outline="")
        self._rr(x1, y1, x2, y2, r=r_card, fill=C_CARD_ALT, outline=bd, width=2.0 if (v_hit or thr_key != "NONE") else 1.4)

        # 标题行
        pad_in = int(round(12 * min(1.3, s_box)))
        title_txt = "◈ NPU 视觉" if v_bd.startswith("NPU") else "◈ 前置视觉"
        cv.create_text(x1 + pad_in, y1 + 20 * s_box, text=title_txt, fill=C_CYAN, anchor="w", font=(FONT_UI, self._fs(12), "bold"))
        fps_txt = f"{v_fps:.0f}fps" if v_on else "离线"
        fps_col = C_GREEN if (v_on and v_fps >= 12.0) else (C_AMBER if v_on else C_TEXT_DIM)
        fps_w = max(int(round(68 * s_box)), self._measure_ui(fps_txt, 9, True) + int(round(22 * s_box)))
        self._draw_pill(x2 - pad_in - fps_w, y1 + 9 * s_box, x2 - pad_in, y1 + 31 * s_box, fps_txt, "#081426", fps_col, fps_col, font_size=9)

        # 左侧实时带框相机画面（按视口自适应整数倍放大，消除黑边）
        right_col_w = max(int(round(112 * s_box)), int((x2 - x1) * 0.34))
        img_max_w = max(140, int((x2 - x1) - pad_in * 2 - right_col_w - int(round(10 * s_box))))
        img_h = max(120, int(y2 - y1 - int(round(48 * s_box))))
        img_x1, img_y1 = x1 + pad_in, y1 + int(round(38 * s_box))
        img_x2, img_y2 = img_x1 + img_max_w, img_y1 + img_h
        cv.create_rectangle(img_x1 - 1, img_y1 - 1, img_x2 + 1, img_y2 + 1, fill="#050912", outline=bd, width=1.6)
        photo = self._get_vision_photo(img_max_w - 4, img_h - 4)
        if photo is not None:
            cv.create_image((img_x1 + img_x2) / 2, (img_y1 + img_y2) / 2, image=photo)
        else:
            cv.create_text(
                (img_x1 + img_x2) / 2, (img_y1 + img_y2) / 2,
                text="前置相机画面\n加载/离线中", fill=C_TEXT_DIM, justify="center", font=(FONT_UI, self._fs(10)),
            )
        # 相机视口四角瞄准标线
        cm = 6
        cL = int(round(12 * min(1.3, s_box)))
        for (px, py, sx, sy) in [
            (img_x1 + cm, img_y1 + cm, 1, 1),
            (img_x2 - cm, img_y1 + cm, -1, 1),
            (img_x1 + cm, img_y2 - cm, 1, -1),
            (img_x2 - cm, img_y2 - cm, -1, -1),
        ]:
            cv.create_line(px, py, px + sx * cL, py, fill=C_CYAN, width=1.8)
            cv.create_line(px, py, px, py + sy * cL, fill=C_CYAN, width=1.8)

        # 右侧三组垂直视觉/战术胶囊（带左侧彩色竖条）
        px1, px2 = img_x2 + int(round(10 * s_box)), x2 - pad_in
        row_gap = int(round(8 * min(1.3, s_box)))
        row_h = max(36, int((img_h - row_gap * 2) / 3))
        thr_zh, thr_fg, thr_bg = THREAT_ZH.get(thr_key, (thr_key, C_TEXT_SUB, "#131e33"))
        open_zh, open_fg, open_bg = OPEN_ZH.get(open_key, (open_key, C_TEXT_SUB, "#131e33"))
        hit_zh, hit_fg, hit_bg = (
            ("视觉命中!", C_GREEN, "#052e16")
            if v_hit
            else (tempo, C_AMBER if tempo == "压迫追分" else (C_BLUE if tempo == "稳守反击" else C_TEXT_SUB), "#0c172a")
        )
        rows = [
            ("来剑威胁", thr_zh, thr_fg, thr_bg),
            ("盾牌空档", open_zh, open_fg, open_bg),
            ("视觉/态势" if v_hit else "当前节奏", hit_zh, hit_fg, hit_bg),
        ]
        for idx, (lbl, val, fg, bg) in enumerate(rows):
            ry1 = img_y1 + idx * (row_h + row_gap)
            ry2 = img_y2 if idx == 2 else min(img_y2, ry1 + row_h)
            rcy = (ry1 + ry2) / 2.0
            self._rr(px1, ry1, px2, ry2, r=int(round(10 * min(1.3, s_box))), fill=bg, outline="#213559", width=1.2)
            self._rr(px1 + 3, ry1 + 6, px1 + 7, ry2 - 6, r=2, fill=fg, outline="")
            cv.create_text((px1 + px2) / 2 + 2, rcy - int(round(12 * s_box)), text=lbl, fill=C_TEXT_SUB, font=(FONT_UI, self._fs(9)))
            cv.create_text((px1 + px2) / 2 + 2, rcy + int(round(11 * s_box)), text=val, fill=fg, font=(FONT_UI, self._fs(12), "bold"))

    def _draw_estop_button(self, x1, y1, x2, y2, st: dict | None, pulse: float):
        cv = self.canvas
        pressed = self._pressed_id == "estop"
        is_estop = bool(st and st.get("phase") == "ESTOP")
        dy = 3 if pressed else 0
        s_box = self._font_scale

        fill = C_RED_DARK if pressed else ("#b91c1c" if (is_estop and pulse < 0.5) else C_RED_DEEP)
        bd = "#fecaca" if (is_estop and pulse > 0.5) else "#f87171"
        r_btn = int(round(22 * min(1.3, s_box)))

        # 立体阴影
        self._rr(x1, y1 + 5, x2, y2 + 5, r=r_btn, fill="#02050c", outline="")
        # 主体
        self._rr(x1, y1 + dy, x2, y2 + dy, r=r_btn, fill=fill, outline=bd, width=2.8 if is_estop else 2.2)
        # 内层警戒描边
        self._rr(x1 + 8, y1 + dy + 8, x2 - 8, y2 + dy - 8, r=max(10, r_btn - 6), fill="", outline="#fca5a5", width=1.0)
        # 工业四角安全瞄准框线
        m, L = int(round(16 * min(1.3, s_box))), int(round(18 * min(1.3, s_box)))
        for (px, py, sx, sy) in [
            (x1 + m, y1 + dy + m, 1, 1),
            (x2 - m, y1 + dy + m, -1, 1),
            (x1 + m, y2 + dy - m, 1, -1),
            (x2 - m, y2 + dy - m, -1, -1),
        ]:
            cv.create_line(px, py, px + sx * L, py, fill="#fecaca", width=2.5)
            cv.create_line(px, py, px, py + sy * L, fill="#fecaca", width=2.5)

        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0 + dy
        cv.create_text(cx, cy - 26 * s_box, text="■  紧急停止", fill=C_TEXT, font=(FONT_UI, self._fs(23), "bold"))
        badge_w = int(round(132 * s_box))
        self._rr(cx - badge_w / 2, cy - 2 * s_box, cx + badge_w / 2, cy + 24 * s_box, r=int(round(8 * min(1.3, s_box))), fill="#450a0a", outline="#fca5a5", width=1.1)
        cv.create_text(cx, cy + 11 * s_box, text="E - S T O P", fill="#fecaca", font=(FONT_MONO, self._fs(13), "bold"))
        cv.create_text(cx, cy + 44 * s_box, text="任意一屏按下，双车毫秒级瞬停", fill="#fee2e2", font=(FONT_UI, self._fs(10), "bold"))

        self._register_btn("estop", x1, y1, x2, y2)

    def _draw_dock_btn(self, bid: str, x1, y1, x2, y2, label: str, bg: str, border: str):
        pressed = self._pressed_id == bid
        r_d = int(round(10 * min(1.3, self._font_scale)))
        self._rr(
            x1, y1 + (1 if pressed else 0), x2, y2 + (1 if pressed else 0),
            r=r_d, fill="#0f172a" if pressed else bg, outline=border, width=1.4,
        )
        self.canvas.create_text(
            (x1 + x2) / 2, (y1 + y2) / 2 + (1 if pressed else 0),
            text=label, fill=C_TEXT, font=(FONT_UI, self._fs(12), "bold"),
        )
        self._register_btn(bid, x1, y1, x2, y2)

    def _draw_arms_switch(self, x1, y1, x2, y2):
        cv = self.canvas
        cy = (y1 + y2) / 2.0
        on = self.arms_enabled
        s_box = self._font_scale
        # 外框背景胶囊
        self._rr(x1, y1, x2, y2, r=int(round(10 * min(1.3, s_box))), fill="#0b1526", outline=C_BORDER_HI if on else C_BORDER, width=1.3)
        # 滑动轨道
        tx1, tx2 = x1 + int(round(10 * s_box)), x1 + int(round(56 * s_box))
        tr = 11 * s_box
        ty1, ty2 = cy - tr, cy + tr
        self._rr(tx1, ty1, tx2, ty2, r=tr, fill=C_GREEN_DEEP if on else "#334155", outline="")
        # 白色圆滑块
        kr = 8.5 * s_box
        kx = tx2 - tr if on else tx1 + tr
        cv.create_oval(kx - kr, cy - kr, kx + kr, cy + kr, fill=C_TEXT, outline="")
        cv.create_text(
            tx2 + int(round(10 * s_box)), cy,
            text="双臂挥剑" if on else "仅底盘",
            fill=C_TEXT if on else C_TEXT_SUB,
            anchor="w",
            font=(FONT_UI, self._fs(12), "bold"),
        )
        self._register_btn("arms", x1, y1, x2, y2)

    def _draw_auto_loop_btn(self, x1, y1, x2, y2):
        pressed = self._pressed_id == "auto_loop"
        on = self.auto_loop_enabled
        bg = "#0f172a" if pressed else (C_GREEN_DEEP if on else "#1e293b")
        bd = "#6ee7b7" if on else "#475569"
        fg = "#ecfdf5" if on else C_TEXT_SUB
        lbl = "⇄ 自动循环: 开" if on else "⇄ 自动循环: 关"
        self._rr(
            x1, y1 + (1 if pressed else 0), x2, y2 + (1 if pressed else 0),
            r=int(round(10 * min(1.3, self._font_scale))), fill=bg, outline=bd, width=1.4 if on else 1.2,
        )
        self.canvas.create_text(
            (x1 + x2) / 2, (y1 + y2) / 2 + (1 if pressed else 0),
            text=lbl, fill=fg, font=(FONT_UI, self._fs(11), "bold"),
        )
        self._register_btn("auto_loop", x1, y1, x2, y2)


def main():
    parser = argparse.ArgumentParser(description="AlohaMini 端侧击剑博弈触屏面板")
    parser.add_argument("--demo", choices=["idle", "fighting", "countdown", "estop", "offline"], default=None)
    parser.add_argument("--role", choices=["sword_a", "shield_b"], default=None)
    parser.add_argument("--fullscreen", action="store_true", help="启动时直接全屏显示")
    args = parser.parse_args()

    cfg = load_config()
    if args.role == "sword_a":
        cfg["ROBOT_ID"] = "sword_a"
        cfg["ROLE_NAME"] = "A 车·右手剑"
    elif args.role == "shield_b":
        cfg["ROBOT_ID"] = "shield_b"
        cfg["ROLE_NAME"] = "B 车·右手剑"

    root = tk.Tk()
    fullscreen = args.fullscreen or (os.environ.get("PANEL_FULLSCREEN", "0") == "1")
    DuelPanelApp(root, cfg, demo_mode=args.demo, fullscreen=fullscreen)
    root.mainloop()


if __name__ == "__main__":
    main()
