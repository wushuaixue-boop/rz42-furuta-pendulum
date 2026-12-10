#!/usr/bin/env python3
"""Real-time (~90-100 Hz) Furuta pendulum controller for Linux SBCs (UART + I2C).

Talks to a PD42S1 closed-loop stepper over non-blocking UART (avoiding Linux's 4 ms
tcdrain() stall while enforcing the >= 2.5 ms inter-command gap) and reads an AS5600
magnetic encoder over I2C during the inter-command gap.
Supports multisine identification (`id`), hand-lift upright balance (`balance`), and
autonomous PLL resonant swing-up + notched delay-augmented LQR (`swingup`).
Always disables the motor cleanly (0xFA 01) on exit, Ctrl+C, or any safety guard fault.
"""
from __future__ import annotations

import argparse
import ctypes
import fcntl
import json
import math
import os
from pathlib import Path
import select
import stat
import struct
import sys
import termios
import threading
import time
import tty

COUNTS_PER_REV = 51200.0
AS5600_COUNTS = 4096.0
TWO_PI = 2.0 * math.pi
SYSTEM = struct.Struct(">fhfffhiiiIBBBB")
SYSTEM_FIELDS = (
    "voltage_v", "phase_current_ma", "flux_mwb", "resistance_ohm", "inductance_mh",
    "speed_rpm", "target_count", "position_count", "position_error_count",
    "pulse_count", "enable_raw", "arrived", "stalled", "address_mode",
)


def wrap_pi(a: float) -> float:
    return (a + math.pi) % TWO_PI - math.pi


def checksum(frame_wo_cs: bytes) -> int:
    return sum(frame_wo_cs) & 0xFF


def make_frame(opcode: int, payload: bytes = b"") -> bytes:
    body = bytes([0xC5, 0x01, opcode]) + payload
    return body + bytes([checksum(body), 0x5C])


class I2CMessage(ctypes.Structure):
    _fields_ = [
        ("address", ctypes.c_uint16),
        ("flags", ctypes.c_uint16),
        ("length", ctypes.c_uint16),
        ("buffer", ctypes.POINTER(ctypes.c_ubyte)),
    ]


class I2CTransfer(ctypes.Structure):
    _fields_ = [("messages", ctypes.POINTER(I2CMessage)), ("count", ctypes.c_uint32)]


class FastAS5600:
    def __init__(self, bus_path: str = "/dev/i2c-3", addr: int = 0x36):
        if not Path(bus_path).exists():
            raise RuntimeError(f"I2C bus device not found: {bus_path}")
        self.bus = open(bus_path, "r+b", buffering=0)
        self.fd = self.bus.fileno()
        self.ioctl = ctypes.CDLL(None, use_errno=True).ioctl
        self.p_status = (ctypes.c_ubyte * 1)(0x0B)
        self.d_status = (ctypes.c_ubyte * 3)()
        self.m_status = (I2CMessage * 2)(
            I2CMessage(addr, 0, 1, self.p_status),
            I2CMessage(addr, 1, 3, self.d_status),
        )
        self.x_status = I2CTransfer(self.m_status, 2)

    def read(self):
        """Read STATUS + RAW_ANGLE in one 0.61 ms I2C transfer."""
        rc = self.ioctl(self.fd, 0x0707, ctypes.byref(self.x_status))
        if rc != 2:
            err = ctypes.get_errno()
            raise OSError(err, os.strerror(err), "AS5600 I2C read")
        st, hi, lo = self.d_status[0], self.d_status[1], self.d_status[2]
        raw = ((hi & 15) << 8) | lo
        md = bool(st & 32)
        return raw, st, md

    def close(self):
        self.bus.close()


class FastPD42:
    """Fast non-blocking UART PD42S1 link (no tcdrain 4 ms stall, strict >=2.5 ms gap)."""

    def __init__(self, dev: str = "/dev/ttyS5", gap_s: float = 0.0025):
        if not Path(dev).exists():
            raise RuntimeError(f"UART device not found: {dev}")
        console_active = Path("/sys/class/tty/console/active")
        if console_active.exists() and Path(dev).name in console_active.read_text().split():
            raise RuntimeError(f"UART {dev} is in use as Linux console")
        self.fd = os.open(dev, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
        self.saved = None
        self.gap_s = gap_s
        self.last_tx_done_s = 0.0
        self.echo_off = False
        try:
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            self.saved = termios.tcgetattr(self.fd)
            tty.setraw(self.fd, termios.TCSANOW)
            attrs = termios.tcgetattr(self.fd)
            attrs[4] = attrs[5] = termios.B115200
            attrs[2] &= ~(termios.CSTOPB | termios.PARENB | termios.CRTSCTS)
            attrs[2] |= termios.CLOCAL | termios.CREAD
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
            # Clear stale RX bytes
            while select.select([self.fd], [], [], 0.005)[0]:
                os.read(self.fd, 512)
        except Exception:
            self.close()
            raise

    def drain_rx(self, wait_s: float = 0.005) -> int:
        """Discard any stale or corrupted bytes sitting in the UART5 RX buffer."""
        dropped = 0
        deadline = time.monotonic() + wait_s
        while True:
            rem = max(0.0, deadline - time.monotonic())
            if not select.select([self.fd], [], [], rem)[0]:
                break
            chunk = os.read(self.fd, 512)
            if not chunk:
                break
            dropped += len(chunk)
        return dropped

    def _wait_gap(self):
        rem = (self.last_tx_done_s + self.gap_s) - time.monotonic()
        if rem > 0.0:
            if rem > 0.0012:
                time.sleep(rem - 0.0006)
            while time.monotonic() < self.last_tx_done_s + self.gap_s:
                pass

    def request(self, opcode: int, reply_payload_len: int, payload: bytes = b"", timeout_s: float = 0.05) -> bytes:
        self._wait_gap()
        frame = make_frame(opcode, payload)
        t_start = time.monotonic()
        n = os.write(self.fd, frame)
        if n != len(frame):
            raise OSError(f"Short UART write {n}/{len(frame)}")
        expected = 6 + reply_payload_len
        buf = bytearray()
        deadline = t_start + timeout_s
        while len(buf) < expected:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise TimeoutError(f"UART timeout op=0x{opcode:02x} got={buf.hex()}")
            if select.select([self.fd], [], [], min(rem, 0.005))[0]:
                chunk = os.read(self.fd, expected - len(buf))
                if not chunk:
                    raise OSError("UART EOF")
                buf.extend(chunk)
        self.last_tx_done_s = time.monotonic()
        if buf[0] != 0xC5 or buf[1] != 0x01 or buf[2] != opcode or buf[-1] != 0x5C:
            raise ValueError(f"Bad frame op=0x{opcode:02x}: {buf.hex()}")
        if buf[-2] != checksum(bytes(buf[:-2])):
            raise ValueError(f"Bad checksum op=0x{opcode:02x}: {buf.hex()}")
        if buf[3] != 0x01:
            raise RuntimeError(f"Driver error result=0x{buf[3]:02x} op=0x{opcode:02x}: {buf.hex()}")
        return bytes(buf[4:-2])

    def send_f2_noack(self, target: int, rpm: int, acc: int):
        """Send 0xF2 when echo_off (0x6F 01) is active."""
        self._wait_gap()
        direction = 0 if target >= 0 else 1
        payload = struct.pack(">BBHI", direction, acc, rpm, abs(target))
        frame = make_frame(0xF2, payload)
        t0 = time.monotonic()
        n = os.write(self.fd, frame)
        if n != len(frame):
            raise OSError(f"Short UART F2 write {n}/{len(frame)}")
        wire_s = len(frame) * 10.0 / 115200.0 + 0.0003
        self.last_tx_done_s = t0 + wire_s

    def send_f2(self, target: int, rpm: int, acc: int):
        if self.echo_off:
            self.send_f2_noack(target, rpm, acc)
            return
        direction = 0 if target >= 0 else 1
        payload = struct.pack(">BBHI", direction, acc, rpm, abs(target))
        self.request(0xF2, 0, payload, timeout_s=0.05)

    def read_position(self) -> int:
        raw = self.request(0x2A, 4, timeout_s=0.04)
        return struct.unpack(">i", raw)[0]

    def read_voltage(self) -> float:
        raw = self.request(0x24, 4, timeout_s=0.04)
        return struct.unpack(">f", raw)[0]

    def read_status(self) -> int:
        return self.request(0x2C, 1, timeout_s=0.04)[0]

    def snapshot(self) -> dict:
        raw = self.request(0x31, SYSTEM.size, timeout_s=0.08)
        d = dict(zip(SYSTEM_FIELDS, SYSTEM.unpack(raw)))
        d["enabled"] = d["enable_raw"] == 0
        d["state"] = self.read_status()
        return d

    def configuration(self) -> dict:
        raw = self.request(0x32, 44, timeout_s=0.08)
        return {
            "mode": raw[0],
            "echo": raw[1],
            "baud": struct.unpack(">I", raw[2:6])[0],
            "max_current_mA": struct.unpack(">H", raw[12:14])[0],
            "stall_protection": raw[28],
        }

    def select_position_mode(self):
        ack = self.request(0x62, 1, bytes([0]), timeout_s=0.08)
        if ack != bytes([0]):
            raise RuntimeError(f"Mode 0 ack mismatch: {ack.hex()}")

    def set_echo_off(self, off: bool):
        if off and not self.echo_off:
            # 0x6F 01 returns no reply on fw 1.9; wait wire + 20ms then verify via 0x32
            self._wait_gap()
            frame = make_frame(0x6F, bytes([1]))
            os.write(self.fd, frame)
            self.last_tx_done_s = time.monotonic() + 0.025
            time.sleep(0.025)
            while select.select([self.fd], [], [], 0.005)[0]:
                os.read(self.fd, 256)
            cfg = self.configuration()
            if cfg["echo"] != 1:
                raise RuntimeError(f"Failed to enable echo-off: {cfg}")
            self.echo_off = True
        elif not off and self.echo_off:
            self.request(0x6F, 0, bytes([0]), timeout_s=0.08)
            self.echo_off = False
            cfg = self.configuration()
            if cfg["echo"] != 0:
                raise RuntimeError(f"Failed to restore echo-on: {cfg}")

    def enable(self):
        if self.echo_off:
            self._wait_gap()
            os.write(self.fd, make_frame(0xFA, bytes([0])))
            self.last_tx_done_s = time.monotonic() + 0.005
            time.sleep(0.005)
        else:
            ack = self.request(0xFA, 1, bytes([0]), timeout_s=0.08)
            if ack != bytes([0]):
                raise RuntimeError(f"Enable ack mismatch: {ack.hex()}")

    def disable(self):
        if self.echo_off:
            self._wait_gap()
            os.write(self.fd, make_frame(0xFA, bytes([1])))
            self.last_tx_done_s = time.monotonic() + 0.005
            time.sleep(0.005)
        else:
            ack = self.request(0xFA, 1, bytes([1]), timeout_s=0.08)
            if ack != bytes([1]):
                raise RuntimeError(f"Disable ack mismatch: {ack.hex()}")

    def safe_shutdown(self) -> dict:
        """Drain any stale UART bytes, restore echo-on if needed, disable cleanly (0xFA 01), and verify off."""
        err = None
        last_health = None
        try:
            time.sleep(0.010)
            self.drain_rx(0.012)
            if self.echo_off:
                for _ in range(3):
                    try:
                        self.set_echo_off(False)
                        break
                    except Exception:
                        time.sleep(0.008)
                        self.drain_rx(0.010)
                        self.echo_off = False
            disable_ok = False
            for _ in range(4):
                try:
                    # If the driver brownout-reset into pulse mode (mode=3), 0xFA 01 is ignored until mode=0!
                    cfg = self.configuration()
                    if cfg["mode"] != 0:
                        self.select_position_mode()
                        time.sleep(0.015)
                    self.disable()
                    disable_ok = True
                    break
                except Exception as exc:
                    err = f"{type(exc).__name__}: {exc}"
                    time.sleep(0.008)
                    self.drain_rx(0.012)
            if not disable_ok:
                # Raw 0xFA 01 fallback before readback verification
                time.sleep(0.006)
                os.write(self.fd, make_frame(0xFA, bytes([1])))
                time.sleep(0.015)
                self.drain_rx(0.012)
            for _ in range(18):
                try:
                    s = self.snapshot()
                    last_health = s
                    if not s["enabled"] and s["phase_current_ma"] == 0 and s["speed_rpm"] == 0:
                        return {"disabled_verified": True, "final_health": s, "error": None}
                except Exception as exc:
                    err = f"{type(exc).__name__}: {exc}"
                    self.drain_rx(0.010)
                time.sleep(0.02)
            return {"disabled_verified": False, "final_health": last_health, "error": err or "still enabled/moving"}
        except Exception as exc:
            err = f"{type(exc).__name__}: {exc}"
            try:
                time.sleep(0.006)
                os.write(self.fd, make_frame(0xFA, bytes([1])))
            except Exception:
                pass
            return {"disabled_verified": False, "final_health": last_health, "error": err}

    def close(self):
        try:
            if self.saved is not None:
                termios.tcsetattr(self.fd, termios.TCSANOW, self.saved)
        finally:
            os.close(self.fd)


class HeartbeatWatchdog:
    def __init__(self, timeout_s: float = 2.0):
        self.timeout_s = timeout_s
        self.last = time.monotonic()
        self.stop_reason = None
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.last = time.monotonic()
        self.thread.start()

    def _run(self):
        while not self.closed.wait(0.02):
            try:
                if select.select([0], [], [], 0)[0]:
                    data = os.read(0, 4096)
                    if not data:
                        self.stop_reason = "stdin EOF"
                        return
                    if b"STOP" in data:
                        self.stop_reason = "operator STOP"
                        return
                    if b"HB" in data:
                        self.last = time.monotonic()
            except OSError as exc:
                self.stop_reason = f"stdin error: {exc}"
                return

    def check(self):
        if self.stop_reason:
            raise RuntimeError(self.stop_reason)
        if time.monotonic() - self.last > self.timeout_s:
            raise RuntimeError(f"heartbeat timeout > {self.timeout_s}s")

    def close(self):
        self.closed.set()
        self.thread.join(timeout=0.5)


class FilteredEstimator:
    """Actual-dt filtered finite difference estimator (same structure as RZ42)."""

    def __init__(self, cutoff_hz: float = 12.0):
        self.cutoff_hz = cutoff_hz
        self.prev_q1 = None
        self.prev_q2 = None
        self.v1 = 0.0
        self.v2 = 0.0

    def reset(self, q1: float, q2: float):
        self.prev_q1 = q1
        self.prev_q2 = q2
        self.v1 = 0.0
        self.v2 = 0.0

    def update(self, q1: float, q2: float, dt: float):
        if self.prev_q1 is not None and dt > 1e-4:
            alpha = 1.0 - math.exp(-TWO_PI * self.cutoff_hz * dt)
            self.v1 += alpha * ((q1 - self.prev_q1) / dt - self.v1)
            self.v2 += alpha * ((q2 - self.prev_q2) / dt - self.v2)
        self.prev_q1 = q1
        self.prev_q2 = q2
        return q1, q2, self.v1, self.v2


def run_trial(args):
    out_dir = Path(args.output)
    out_dir.mkdir(parents=True, exist_ok=True)
    ctrl_cfg = json.loads(Path(args.config).read_text(encoding="utf-8")) if args.config else {}

    motor = FastPD42(dev=args.uart_dev, gap_s=args.gap_ms / 1000.0)
    enc = FastAS5600(bus_path=args.i2c_bus, addr=args.i2c_addr)
    wd = None if args.no_watchdog else HeartbeatWatchdog(timeout_s=args.lease_timeout_s)
    if wd is not None:
        wd.start()

    meta = {
        "mode": args.mode,
        "rate_hz": args.rate,
        "duration_s": args.duration,
        "rpm": args.rpm,
        "acc": args.acc,
        "q1_limit_deg": args.q1_limit_deg,
        "echo_off": args.echo_off,
        "config": ctrl_cfg,
        "completed": False,
        "error": None,
        "events": [],
    }

    csv_file = (out_dir / "trace.csv").open("w", encoding="utf-8", newline="")
    csv_file.write("t_s,dt_ms,q1_rad,q2_rad,qd1_est,qd2_est,delta_rad,u_cmd_rad,ctrl_mode,rtt_read_ms,rtt_cmd_ms,voltage_v,q2_raw,q2_md\n")

    armed = False
    try:
        # Preflight (retry initial AS5600 read in case of 1-shot I2C EAGAIN)
        cfg = motor.configuration()
        st = motor.snapshot()
        raw0 = st0 = md0 = None
        for attempt in range(4):
            try:
                raw0, st0, md0 = enc.read()
                break
            except OSError:
                if attempt == 3:
                    raise
                time.sleep(0.005)
        meta["preflight"] = {"cfg": cfg, "motor": st, "as5600": {"raw": raw0, "status": st0, "md": md0}}

        if cfg["stall_protection"] != 1 or cfg["mode"] not in (0, 3):
            raise RuntimeError(f"Unsuitable driver config: {cfg}")
        if not (12.0 <= st["voltage_v"] <= 32.0) or st["stalled"] or st["speed_rpm"] != 0 or st["state"] not in (0, 1):
            raise RuntimeError(f"Motor not ready/stationary: {st}")
        if not md0:
            raise RuntimeError("AS5600 magnet not detected")

        if cfg["mode"] == 3:
            motor.select_position_mode()
        motor.disable()
        for _ in range(15):
            st = motor.snapshot()
            if not st["enabled"] and st["phase_current_ma"] == 0 and st["speed_rpm"] == 0:
                break
            time.sleep(0.02)
        if st["enabled"] or st["phase_current_ma"] != 0:
            raise RuntimeError(f"Could not verify disabled 0mA before start: {st}")

        center_count = st["position_count"] if args.center_count is None else args.center_count
        if abs(st["position_count"] - center_count) * 360.0 / COUNTS_PER_REV > 5.0:
            raise RuntimeError(f"Arm {st['position_count']} is >5 deg from center {center_count}")
        q2_down_raw = args.q2_down_raw
        q2_sign = args.q2_sign  # -1 canonical for installed rig
        meta["center_count"] = center_count
        meta["q2_down_raw"] = q2_down_raw
        meta["q2_sign"] = q2_sign

        # Initialize continuous unwrapping around initial angle
        init_diff = ((raw0 - q2_down_raw + 2048) % 4096) - 2048
        q2_prev_raw = raw0
        q2_unwrapped = q2_sign * init_diff * TWO_PI / AS5600_COUNTS

        q1_limit_rad = math.radians(args.q1_limit_deg)
        cmd_limit_rad = math.radians(args.cmd_limit_deg)
        Ts = 1.0 / args.rate
        est = FilteredEstimator(cutoff_hz=ctrl_cfg.get("velocity_cutoff_hz", 12.0))
        q1_init = (st["position_count"] - center_count) * TWO_PI / COUNTS_PER_REV
        est.reset(q1_init, q2_unwrapped)

        # Controller parameters
        K = [float(v) for v in ctrl_cfg.get("K", [0.0, 0.0, 0.0, 0.0])]
        if len(K) not in (4, 5, 6):
            raise ValueError(f"Unsupported K length {len(K)} (expected 4, 5, or 6)")
        catch_rad = math.radians(ctrl_cfg.get("catch_angle_deg", 18.0))
        bal_catch_rad = math.radians(ctrl_cfg.get("balance_catch_angle_deg", ctrl_cfg.get("catch_angle_deg", 15.0)))
        bal_hold_ticks = int(ctrl_cfg.get("balance_hold_ticks", 4))
        drop_rad = math.radians(ctrl_cfg.get("drop_angle_deg", 38.0))
        catch_rate = float(ctrl_cfg.get("catch_rate", 7.5))
        bal_catch_rate = float(ctrl_cfg.get("balance_catch_rate", ctrl_cfg.get("catch_rate", 4.5)))
        catch_arm_max = math.radians(ctrl_cfg.get("catch_arm_max_deg", 42.0))
        catch_arm_rate = float(ctrl_cfg.get("catch_arm_rate", 8.0))
        arm_return_rate = float(ctrl_cfg.get("arm_return_rate", 0.35))
        cmd_slew_radps = float(ctrl_cfg.get("cmd_slew_radps", 14.0))
        cmd_notch = ctrl_cfg.get("cmd_notch", None)
        if cmd_notch is not None:
            cmd_notch = [float(v) for v in cmd_notch]
            if len(cmd_notch) != 5:
                raise ValueError(f"cmd_notch must have 5 biquad coeffs [b0,b1,b2,a1,a2], got {len(cmd_notch)}")

        def lqr_target(q1_v: float, delta_v: float, qd1_v: float, qd2_v: float, q1_eq_v: float, u1_v: float, u2_v: float) -> float:
            if len(K) == 4:
                return q1_eq_v - (K[0] * (q1_v - q1_eq_v) + K[1] * delta_v + K[2] * qd1_v + K[3] * qd2_v)
            if len(K) == 5:
                return u1_v - (
                    K[0] * (q1_v - q1_eq_v) + K[1] * delta_v + K[2] * qd1_v + K[3] * qd2_v + K[4] * (u1_v - q1_eq_v)
                )
            return u1_v - (
                K[0] * (q1_v - q1_eq_v) + K[1] * delta_v + K[2] * qd1_v + K[3] * qd2_v
                + K[4] * (u1_v - q1_eq_v) + K[5] * (u2_v - q1_eq_v)
            )

        # Swing-up parameters
        w2 = ctrl_cfg.get("omega2", 156.6)
        E_up = 2.0 * w2 * (1.0 + ctrl_cfg.get("energy_margin", 0.0))
        pump_mode = ctrl_cfg.get("pump_mode", "linear")
        pump_gain = ctrl_cfg.get("pump_gain", 0.22)
        pump_energy_band = ctrl_cfg.get("pump_energy_band", 0.35)
        pump_amp = math.radians(ctrl_cfg.get("pump_amp_deg", 35.0))
        pump_filter_hz = ctrl_cfg.get("pump_filter_hz", 5.0)
        kick_amp = math.radians(ctrl_cfg.get("kick_amp_deg", 12.0))
        kick_duration = ctrl_cfg.get("kick_duration_s", 0.22)
        kick_rearm = ctrl_cfg.get("kick_rearm_s", 0.5)
        kick_energy = ctrl_cfg.get("kick_energy", 2.0)
        min_dwell_s = ctrl_cfg.get("min_dwell_s", 0.15)

        if args.mode == "balance":
            ctrl_mode = "WAIT_UPRIGHT"
        elif args.mode == "swingup":
            ctrl_mode = "SWING_UP"
        else:
            ctrl_mode = "ID"

        if args.echo_off:
            motor.set_echo_off(True)

        # Enable only after all preflight checks pass (for balance mode, wait until upright BEFORE enabling!)
        if args.mode != "balance":
            motor.enable()
            armed = True

        t_start = time.monotonic()
        t_prev = t_start
        t_mode = -1e9
        q1_eq = q1_init
        last_cmd = q1_init
        uc1_prev = q1_init
        uc2_prev = q1_init
        ua1_prev = q1_init
        ua2_prev = q1_init
        pos_count = st["position_count"]
        sf = 0.0
        pll_th = 0.0
        pll_v2f = 0.0
        pll_t0 = 0.0
        kick_until = -1.0
        low_since = 0.0
        voltage_v = st["voltage_v"]
        consec_i2c_err = 0
        total_i2c_err = 0
        consec_uart_err = 0
        total_uart_err = 0
        upright_hold_cnt = 0
        cycles = 0
        catch_count = 0
        balance_time_s = 0.0
        max_balance_streak_s = 0.0
        cur_balance_streak_s = 0.0
        last_volt_check = t_start
        last_status_check = t_start - 0.5
        next_t = t_start

        print(json.dumps({"kind": "started", "mode": args.mode, "center_count": center_count, "q2_deg": math.degrees(q2_unwrapped)}), flush=True)

        while True:
            if wd is not None:
                wd.check()
            t_now = time.monotonic()
            elapsed = t_now - t_start
            if elapsed >= args.duration:
                break
            dt = t_now - t_prev if cycles > 0 else Ts
            t_prev = t_now

            # 1. Read PD42 position (0x2A), tolerating a single isolated EMI frame glitch
            tr0 = time.monotonic()
            try:
                pos_count = motor.read_position()
                consec_uart_err = 0
            except (ValueError, TimeoutError) as exc:
                consec_uart_err += 1
                total_uart_err += 1
                motor.drain_rx(0.002)
                meta["events"].append({"t": round(elapsed, 3), "mode": "UART_GLITCH_READ", "err": str(exc), "consec": consec_uart_err})
                if consec_uart_err >= 2 or total_uart_err >= 5:
                    raise RuntimeError(f"UART read error threshold exceeded ({consec_uart_err} consec, {total_uart_err} total): {exc}") from exc
            rtt_read_ms = (time.monotonic() - tr0) * 1000.0
            q1 = (pos_count - center_count) * TWO_PI / COUNTS_PER_REV

            # 2. Read AS5600 during the mandatory 2.2 ms UART inter-command gap!
            try:
                raw, st_b, md = enc.read()
                consec_i2c_err = 0
            except OSError as exc:
                consec_i2c_err += 1
                total_i2c_err += 1
                meta["events"].append({"t": round(elapsed, 3), "mode": "I2C_ERR", "errno": exc.errno, "q1_deg": round(math.degrees(q1), 1), "consec": consec_i2c_err})
                if consec_i2c_err >= 5 or total_i2c_err >= 30:
                    raise RuntimeError(f"AS5600 I2C error threshold exceeded ({consec_i2c_err} consec, {total_i2c_err} total, errno={exc.errno})") from exc
                raw, md = q2_prev_raw, True

            if not md:
                raise RuntimeError("AS5600 lost magnet detection")
            d_raw = ((raw - q2_prev_raw + 2048) % 4096) - 2048
            q2_prev_raw = raw
            q2_unwrapped += q2_sign * d_raw * TWO_PI / AS5600_COUNTS

            # Periodic voltage & status checks (staggered & spaced so 97% of ticks have exact 10.0 ms dt)
            if t_now - last_volt_check >= 0.50:
                try:
                    voltage_v = motor.read_voltage()
                    last_volt_check = t_now
                    consec_uart_err = 0
                except (ValueError, TimeoutError) as exc:
                    consec_uart_err += 1
                    total_uart_err += 1
                    motor.drain_rx(0.002)
                    meta["events"].append({"t": round(elapsed, 3), "mode": "UART_GLITCH_VOLT", "err": str(exc)})
                    if consec_uart_err >= 2 or total_uart_err >= 5:
                        raise RuntimeError(f"UART voltage error threshold exceeded: {exc}") from exc
                if not (11.2 <= voltage_v <= 32.0):
                    raise RuntimeError(f"Bus voltage out of range: {voltage_v:.2f} V")
            elif t_now - last_status_check >= 1.00:
                try:
                    drv_st = motor.read_status()
                    last_status_check = t_now
                    consec_uart_err = 0
                except (ValueError, TimeoutError) as exc:
                    consec_uart_err += 1
                    total_uart_err += 1
                    motor.drain_rx(0.002)
                    meta["events"].append({"t": round(elapsed, 3), "mode": "UART_GLITCH_STATUS", "err": str(exc)})
                    if consec_uart_err >= 2 or total_uart_err >= 5:
                        raise RuntimeError(f"UART status error threshold exceeded: {exc}") from exc
                    drv_st = 1
                if drv_st not in (0, 1, 2):
                    raise RuntimeError(f"Driver protective state {drv_st}")

            if abs(q1) > q1_limit_rad:
                raise RuntimeError(f"Arm guard exceeded: q1={math.degrees(q1):.2f} deg > ±{args.q1_limit_deg}")

            q1_e, q2_e, qd1, qd2 = est.update(q1, q2_unwrapped, dt)
            delta = wrap_pi(q2_e - math.pi)

            # 3. Compute command by mode
            send_cmd = armed
            u_cmd = last_cmd

            if args.mode == "id":
                # Smooth raised-cosine enveloped multisine (0.5, 1.1, 1.9, 2.7 Hz) inside ±amp_deg
                ramp = 1.0
                if elapsed < 0.8:
                    ramp = 0.5 * (1.0 - math.cos(math.pi * elapsed / 0.8))
                elif elapsed > args.duration - 0.8:
                    ramp = 0.5 * (1.0 - math.cos(math.pi * max(0.0, args.duration - elapsed) / 0.8))
                amp = math.radians(args.id_amp_deg)
                sig = (
                    0.35 * math.sin(TWO_PI * 0.6 * elapsed)
                    + 0.30 * math.sin(TWO_PI * 1.3 * elapsed + 0.7)
                    + 0.20 * math.sin(TWO_PI * 2.1 * elapsed + 1.9)
                    + 0.15 * math.sin(TWO_PI * 3.1 * elapsed + 3.2)
                )
                u_cmd = max(-cmd_limit_rad, min(cmd_limit_rad, ramp * amp * sig))

            elif args.mode == "balance":
                if ctrl_mode == "WAIT_UPRIGHT":
                    # Wait passively (motor DISABLED) until user holds pendulum calmly upright for bal_hold_ticks
                    q1_eq = q1_e
                    last_cmd = q1_e
                    uc1_prev = q1_e
                    uc2_prev = q1_e
                    ua1_prev = q1_e
                    ua2_prev = q1_e
                    if abs(delta) < bal_catch_rad and abs(qd2) < bal_catch_rate and abs(q1_e) < catch_arm_max and abs(qd1) < catch_arm_rate:
                        upright_hold_cnt += 1
                    else:
                        upright_hold_cnt = 0
                    if upright_hold_cnt >= bal_hold_ticks:
                        motor.enable()
                        armed = True
                        send_cmd = True
                        ctrl_mode = "LQR_BALANCE"
                        t_mode = elapsed
                        catch_count += 1
                        meta["events"].append({"t": round(elapsed, 3), "mode": "LQR_BALANCE", "delta_deg": round(math.degrees(delta), 2), "qd2": round(qd2, 2), "q1_deg": round(math.degrees(q1_e), 2)})
                        print(json.dumps({"kind": "caught", "t": round(elapsed, 3), "delta_deg": round(math.degrees(delta), 2)}), flush=True)
                if ctrl_mode == "LQR_BALANCE":
                    if abs(delta) > drop_rad:
                        meta["events"].append({"t": round(elapsed, 3), "mode": "DROPPED", "delta_deg": round(math.degrees(delta), 2), "q1_deg": round(math.degrees(q1_e), 2)})
                        print(json.dumps({"kind": "dropped", "t": round(elapsed, 3), "delta_deg": round(math.degrees(delta), 2)}), flush=True)
                        # Clean disable on drop during hand-lift balance test!
                        motor.disable()
                        armed = False
                        send_cmd = False
                        ctrl_mode = "DROPPED"
                        break
                    step_eq = arm_return_rate * dt
                    q1_eq -= max(-step_eq, min(step_eq, q1_eq))
                    uc0 = max(-cmd_limit_rad, min(cmd_limit_rad, lqr_target(q1_e, delta, qd1, qd2, q1_eq, uc1_prev, uc2_prev)))
                    if cmd_notch is not None:
                        b0, b1, b2, a1, a2 = cmd_notch
                        ua0 = b0 * uc0 + b1 * uc1_prev + b2 * uc2_prev - a1 * ua1_prev - a2 * ua2_prev
                    else:
                        ua0 = uc0
                    uc2_prev, uc1_prev = uc1_prev, uc0
                    ua2_prev, ua1_prev = ua1_prev, ua0
                    slew_step = cmd_slew_radps * dt
                    u_cmd = last_cmd + max(-slew_step, min(slew_step, ua0 - last_cmd))
                    u_cmd = max(-cmd_limit_rad, min(cmd_limit_rad, u_cmd))
                    balance_time_s += dt
                    cur_balance_streak_s += dt
                    max_balance_streak_s = max(max_balance_streak_s, cur_balance_streak_s)

            elif args.mode == "swingup":
                dwell_ok = (elapsed - t_mode) >= min_dwell_s
                if (
                    ctrl_mode == "SWING_UP" and dwell_ok
                    and abs(delta) < catch_rad and abs(qd2) < catch_rate
                    and abs(q1_e) < catch_arm_max and abs(qd1) < catch_arm_rate
                ):
                    ctrl_mode = "LQR_BALANCE"
                    t_mode = elapsed
                    q1_eq = q1_e
                    uc1_prev = last_cmd
                    uc2_prev = last_cmd
                    ua1_prev = last_cmd
                    ua2_prev = last_cmd
                    catch_count += 1
                    meta["events"].append({"t": round(elapsed, 3), "mode": "LQR_BALANCE", "delta_deg": round(math.degrees(delta), 2), "qd2": round(qd2, 2), "q1_deg": round(math.degrees(q1_e), 2)})
                    print(json.dumps({"kind": "caught", "t": round(elapsed, 3), "delta_deg": round(math.degrees(delta), 2)}), flush=True)
                elif ctrl_mode == "LQR_BALANCE" and dwell_ok and (abs(delta) > drop_rad or abs(q1_e) > cmd_limit_rad * 0.92):
                    ctrl_mode = "SWING_UP"
                    t_mode = elapsed
                    sf = 0.0
                    pll_th = 0.0
                    pll_v2f = 0.0
                    pll_t0 = elapsed
                    uc1_prev = last_cmd
                    uc2_prev = last_cmd
                    ua1_prev = last_cmd
                    ua2_prev = last_cmd
                    low_since = elapsed
                    cur_balance_streak_s = 0.0
                    meta["events"].append({"t": round(elapsed, 3), "mode": "SWING_UP", "delta_deg": round(math.degrees(delta), 2), "q1_deg": round(math.degrees(q1_e), 2)})
                    print(json.dumps({"kind": "lost", "t": round(elapsed, 3), "delta_deg": round(math.degrees(delta), 2)}), flush=True)

                E = 0.5 * qd2 * qd2 + w2 * (1.0 - math.cos(q2_e))
                alpha_p = 1.0 - math.exp(-TWO_PI * pump_filter_hz * dt)
                sf += alpha_p * (qd2 * math.cos(q2_e) - sf)
                if ctrl_mode == "LQR_BALANCE":
                    step_eq = arm_return_rate * dt
                    q1_eq -= max(-step_eq, min(step_eq, q1_eq))
                    uc0 = max(-cmd_limit_rad, min(cmd_limit_rad, lqr_target(q1_e, delta, qd1, qd2, q1_eq, uc1_prev, uc2_prev)))
                    if cmd_notch is not None:
                        b0, b1, b2, a1, a2 = cmd_notch
                        ua0 = b0 * uc0 + b1 * uc1_prev + b2 * uc2_prev - a1 * ua1_prev - a2 * ua2_prev
                    else:
                        ua0 = uc0
                    uc2_prev, uc1_prev = uc1_prev, uc0
                    ua2_prev, ua1_prev = ua1_prev, ua0
                    slew_step = cmd_slew_radps * dt
                    u_cmd = last_cmd + max(-slew_step, min(slew_step, ua0 - last_cmd))
                    u_cmd = max(-cmd_limit_rad, min(cmd_limit_rad, u_cmd))
                    balance_time_s += dt
                    cur_balance_streak_s += dt
                    max_balance_streak_s = max(max_balance_streak_s, cur_balance_streak_s)
                else:
                    if pump_mode == "pll":
                        wn = math.sqrt(w2)
                        pll_v2f += alpha_p * (qd2 - pll_v2f)
                        q2w = wrap_pi(q2_e)
                        e_norm = min(0.95, E / (2.0 * w2))
                        w_inst = wn * (1.0 - 0.25 * e_norm)
                        if E > 3.0 and abs(q2w) < 2.5:
                            phi_meas = math.atan2(q2w, pll_v2f / wn)
                            p_err = wrap_pi(phi_meas - pll_th)
                        else:
                            p_err = 0.0
                        pll_th += dt * (w_inst + pump_gain * p_err)
                        ramp_su = min(1.0, (elapsed - pll_t0) / 0.30)
                        e_fac = max(0.0, min(1.0, (E_up - E) / (pump_energy_band * E_up)))
                        su_raw = pump_amp * ramp_su * e_fac * math.cos(pll_th) * math.cos(q2_e)
                        slew_step = cmd_slew_radps * dt
                        uc0 = uc1_prev + max(-slew_step, min(slew_step, su_raw - uc1_prev))
                        if cmd_notch is not None:
                            b0, b1, b2, a1, a2 = cmd_notch
                            ua0 = b0 * uc0 + b1 * uc1_prev + b2 * uc2_prev - a1 * ua1_prev - a2 * ua2_prev
                        else:
                            ua0 = uc0
                        uc2_prev, uc1_prev = uc1_prev, uc0
                        ua2_prev, ua1_prev = ua1_prev, ua0
                        u_cmd = max(-cmd_limit_rad, min(cmd_limit_rad, ua0))
                    else:
                        if E >= kick_energy:
                            low_since = elapsed
                        if elapsed < kick_until:
                            raw_u = kick_amp
                        elif elapsed - low_since >= kick_rearm:
                            kick_until = elapsed + kick_duration
                            low_since = elapsed + kick_duration
                            raw_u = kick_amp
                        elif pump_mode == "tanh":
                            e_factor = max(0.0, min(1.0, (E_up - E) / (pump_energy_band * E_up)))
                            raw_u = pump_amp * e_factor * math.tanh(pump_gain * sf)
                        else:
                            raw_u = pump_gain * max(0.0, 1.0 - E / E_up) * sf
                        raw_u = max(-pump_amp, min(pump_amp, raw_u))
                        uc2_prev, uc1_prev = uc1_prev, raw_u
                        ua2_prev, ua1_prev = ua1_prev, raw_u
                        slew_step = cmd_slew_radps * dt
                        u_cmd = last_cmd + max(-slew_step, min(slew_step, raw_u - last_cmd))
                        u_cmd = max(-cmd_limit_rad, min(cmd_limit_rad, u_cmd))

            # 4. Send PD42 position command (0xF2)
            rtt_cmd_ms = 0.0
            if send_cmd:
                target_cnt = center_count + round(u_cmd * COUNTS_PER_REV / TWO_PI)
                if target_cnt < 0:
                    raise RuntimeError(f"Negative target count rejected: {target_cnt}")
                tc0 = time.monotonic()
                try:
                    motor.send_f2(target_cnt, args.rpm, args.acc)
                    consec_uart_err = 0
                except (ValueError, TimeoutError) as exc:
                    consec_uart_err += 1
                    total_uart_err += 1
                    motor.drain_rx(0.002)
                    meta["events"].append({"t": round(elapsed, 3), "mode": "UART_GLITCH_F2", "err": str(exc), "consec": consec_uart_err})
                    if consec_uart_err >= 2 or total_uart_err >= 5:
                        raise RuntimeError(f"UART F2 error threshold exceeded: {exc}") from exc
                rtt_cmd_ms = (time.monotonic() - tc0) * 1000.0
                last_cmd = u_cmd

            csv_file.write(
                f"{elapsed:.6f},{dt*1000:.2f},{q1_e:.6f},{q2_e:.6f},{qd1:.4f},{qd2:.4f},"
                f"{delta:.6f},{u_cmd:.6f},{ctrl_mode},{rtt_read_ms:.2f},{rtt_cmd_ms:.2f},"
                f"{voltage_v:.3f},{raw},{int(md)}\n"
            )
            cycles += 1

            # Pace to next fixed tick (never compress dt < Ts into bursty 9 ms catch-up ticks!)
            next_t = max(next_t + Ts, t_now + Ts)
            rem = next_t - time.monotonic()
            if rem > 0.0012:
                time.sleep(rem - 0.0006)
            while time.monotonic() < next_t:
                pass

        meta["completed"] = True
        meta["summary"] = {
            "cycles": cycles,
            "mean_hz": round(cycles / max(time.monotonic() - t_start, 1e-6), 2),
            "catch_count": catch_count,
            "balance_time_s": round(balance_time_s, 3),
            "max_balance_streak_s": round(max_balance_streak_s, 3),
            "total_uart_err": total_uart_err,
            "total_i2c_err": total_i2c_err,
        }
    except Exception as exc:
        meta["error"] = f"{type(exc).__name__}: {exc}"
    finally:
        csv_file.flush()
        csv_file.close()
        shutdown = motor.safe_shutdown()
        meta["shutdown"] = shutdown
        meta["disabled_verified"] = shutdown["disabled_verified"]
        (out_dir / "metadata.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
        print(json.dumps({"kind": "finished", "completed": meta["completed"], "disabled_verified": meta["disabled_verified"], "error": meta["error"], "summary": meta.get("summary")}), flush=True)
        enc.close()
        motor.close()
        if wd is not None:
            wd.close()
    return 0 if (meta["completed"] and meta["disabled_verified"]) else 1


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", required=True, choices=("id", "balance", "swingup"))
    p.add_argument("--output", required=True)
    p.add_argument("--config", default="")
    p.add_argument("--duration", type=float, default=6.0)
    p.add_argument("--rate", type=float, default=100.0)
    p.add_argument("--rpm", type=int, default=600)
    p.add_argument("--acc", type=int, default=200)
    p.add_argument("--gap-ms", type=float, default=2.5)
    p.add_argument("--q1-limit-deg", type=float, default=25.0)
    p.add_argument("--cmd-limit-deg", type=float, default=15.0)
    p.add_argument("--id-amp-deg", type=float, default=12.0)
    p.add_argument("--center-count", type=int, default=None)
    p.add_argument("--uart-dev", default="/dev/ttyS5", help="PD42S1 UART device path")
    p.add_argument("--i2c-bus", default="/dev/i2c-3", help="AS5600 I2C bus device path")
    p.add_argument("--i2c-addr", type=lambda s: int(s, 0), default=0x36, help="AS5600 I2C address")
    p.add_argument("--no-watchdog", action="store_true", help="Run interactively without stdin HB lease (Ctrl+C still disables cleanly)")
    p.add_argument("--q2-down-raw", type=float, default=1821.5)
    p.add_argument("--q2-sign", type=int, default=-1)
    p.add_argument("--lease-timeout-s", type=float, default=2.0)
    p.add_argument("--echo-off", action="store_true")
    raise SystemExit(run_trial(p.parse_args()))


if __name__ == "__main__":
    main()
