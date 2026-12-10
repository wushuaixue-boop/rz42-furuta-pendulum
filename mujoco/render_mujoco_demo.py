#!/usr/bin/env python3
"""Render a synchronized MuJoCo 3-D physics GIF using the exact real-hardware parameters.

Runs full 3-D rigid-body MuJoCo simulation (`mujoco/rz42_hardware_matched.xml`,
calibrated to the physical rig's identified omega2, kappa, beta, phi) coupled to
the identified loaded PD42S1 position servo (ws = 140 rad/s, zeta = 0.12,
tau = 12 ms), 14-bit arm / 12-bit AS5600 encoder quantization, and the exact
90 Hz notched delay-augmented du-LQR + PLL swing-up controller in
`hardware/upright_config.json`.

Output (`results/demo_swingup.gif`) is time- and camera-synchronized with
`results/kane_ode_sim.gif` and `results/real_hardware_demo.gif`.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO = Path(__file__).resolve().parent.parent
TWO_PI = 2.0 * math.pi

# Synchronized showcase window matching the real hardware video (140 frames @ 12.5 fps = 80 ms exact)
T_START_SYNC = 0.97
FPS_SYNC = 12.5
N_FRAMES_SYNC = 140  # 11.200 s exact real-time, zero GIF centisecond drift
DURATION_SYNC = N_FRAMES_SYNC / FPS_SYNC
FRAME_W, FRAME_H = 320, 380
HEADER_H = 44


def wrap_pi(a: float) -> float:
    return (a + math.pi) % TWO_PI - math.pi


def load_font(size: int, bold: bool = False, mono: bool = False):
    candidates = []
    if mono:
        candidates += [
            "C:/Windows/Fonts/consolab.ttf" if bold else "C:/Windows/Fonts/consola.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        ]
    else:
        candidates += [
            "C:/Windows/Fonts/segoeuib.ttf" if bold else "C:/Windows/Fonts/segoeui.ttf",
            "C:/Windows/Fonts/arialbd.ttf" if bold else "C:/Windows/Fonts/arial.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        ]
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def draw_header(img: Image.Image, label: str, mode: str, t_s: float, q2_rad: float) -> Image.Image:
    """Stamp the uniform 44 px status banner shared by all 3 showcase GIFs."""
    canvas = Image.new("RGB", (FRAME_W, FRAME_H), (248, 249, 250))
    canvas.paste(img, (0, HEADER_H))
    draw = ImageDraw.Draw(canvas)
    f_title = load_font(13, bold=True)
    f_mono = load_font(12, bold=False, mono=True)

    is_bal = mode == "LQR_BALANCE"
    accent = (27, 127, 75) if is_bal else (42, 111, 219)
    mode_txt = "LQR BALANCE" if is_bal else "SWING-UP"
    draw.rectangle([0, 0, FRAME_W, HEADER_H], fill=(248, 249, 250))
    draw.line([0, HEADER_H - 1, FRAME_W, HEADER_H - 1], fill=(215, 220, 226), width=1)
    draw.rectangle([0, 0, 5, HEADER_H - 1], fill=accent)
    draw.text((12, 5), f"{label}  |  {mode_txt}", fill=accent, font=f_title)

    if is_bal:
        delta_deg = math.degrees(wrap_pi(q2_rad - math.pi))
        sub = f"t ={t_s:6.2f} s   delta = {delta_deg:+5.1f} deg"
    else:
        q2_deg = math.degrees(wrap_pi(q2_rad))
        sub = f"t ={t_s:6.2f} s   q2    = {q2_deg:+5.0f} deg"
    draw.text((12, 24), sub, fill=(55, 65, 81), font=f_mono)
    return canvas


def import_mujoco():
    """Import the installed `mujoco` package even when run from the repo root."""
    repo_str = str(REPO)
    saved = list(sys.path)
    try:
        sys.path = [p for p in sys.path if p not in ("", repo_str, str(Path(__file__).resolve().parent))]
        import mujoco  # type: ignore
        return mujoco
    finally:
        sys.path = saved


def simulate_and_render(xml_path: Path, cfg_path: Path, out_path: Path):
    mujoco = import_mujoco()
    cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    plant = cfg["identified_plant"]

    m = mujoco.MjModel.from_xml_path(str(xml_path))
    d = mujoco.MjData(m)
    qa = int(m.joint("arm_joint").qposadr[0])
    qp = int(m.joint("pendulum_joint").qposadr[0])
    va = int(m.joint("arm_joint").dofadr[0])
    vp = int(m.joint("pendulum_joint").dofadr[0])
    g_pen = m.geom("pendulum").id

    # Verify exact rigid-body ratios directly from MuJoCo's mass matrix and bias
    mujoco.mj_resetData(m, d)
    d.qpos[qp] = 0.001
    mujoco.mj_forward(m, d)
    M = np.zeros((m.nv, m.nv))
    mujoco.mj_fullM(m, d, M)
    J1 = float(M[va, va])
    J2 = float(M[vp, vp])
    kappa_mj = float(M[vp, va] / J2)
    omega2_mj = float(d.qfrc_bias[vp] / (J2 * math.sin(d.qpos[qp])))
    beta_mj = float(m.dof_damping[vp] / J2)
    phi_mj = float(m.dof_frictionloss[vp] / J2)
    print(f"MuJoCo verified ratios: omega2={omega2_mj:.2f}, kappa={kappa_mj:.3f}, beta={beta_mj:.2f}, phi={phi_mj:.2f}")

    # Real identified loaded PD42S1 position servo + transport delay
    ws = float(plant["ws_rad_s"])
    zeta = float(plant["zeta"])
    tau_s = float(plant["tau_s"])
    kp_s = J1 * ws * ws
    kd_eff = max(0.0, J1 * 2.0 * zeta * ws - float(m.dof_damping[va]))
    dt_sim = float(m.opt.timestep)
    dt_ctrl = 0.01115  # 89.65 Hz mean control rate of real hardware
    delay_steps = max(1, int(round(tau_s / dt_sim)))
    n_sub = int(round(dt_ctrl / dt_sim))

    # Exact controller parameters from hardware/upright_config.json
    K = np.asarray(cfg["K"], dtype=float)
    b0, b1, b2, a1, a2 = [float(v) for v in cfg["cmd_notch"]]
    w2 = float(cfg["omega2"])
    wn = math.sqrt(w2)
    vel_fc = float(cfg["velocity_cutoff_hz"])
    cmd_slew = float(cfg["cmd_slew_radps"])
    arm_return = float(cfg["arm_return_rate"])
    E_up = 2.0 * w2 * (1.0 + float(cfg["energy_margin"]))
    pump_amp = math.radians(float(cfg["pump_amp_deg"]))
    pump_gain = float(cfg["pump_gain"])
    pump_band = float(cfg["pump_energy_band"])
    pump_fc = float(cfg["pump_filter_hz"])
    catch_rad = math.radians(float(cfg["catch_angle_deg"]))
    catch_rate = float(cfg["catch_rate"])
    catch_arm = math.radians(float(cfg["catch_arm_max_deg"]))
    catch_arm_rate = float(cfg["catch_arm_rate"])
    drop_rad = math.radians(float(cfg["drop_angle_deg"]))
    min_dwell = float(cfg["min_dwell_s"])
    cmd_lim = math.radians(65.0)

    # Realistic 14-bit arm & 12-bit AS5600 encoder quantization + noise
    rng = np.random.default_rng(42)
    lsb1 = TWO_PI / 16384.0
    lsb2 = TWO_PI / 4096.0

    # Initialize at exact real-hardware rest pose (q1 = 0, q2 = +0.66 deg)
    mujoco.mj_resetData(m, d)
    q1_0, q2_0 = 0.0, math.radians(0.66)
    d.qpos[qa], d.qpos[qp] = q1_0, q2_0
    mujoco.mj_forward(m, d)
    u_buf = [0.0] * delay_steps

    prev_q1, prev_q2 = q1_0, q2_0
    v1 = v2 = uc1 = uc2 = ua1 = ua2 = u_sent = q1_eq = 0.0
    pll_th = pll_v2f = pll_t0 = 0.0
    mode = "SWING_UP"
    t_mode = -1e9
    events = []

    target_times = T_START_SYNC + np.arange(N_FRAMES_SYNC) / float(FPS_SYNC)
    next_frame = 0
    body_h = FRAME_H - HEADER_H
    renderer = mujoco.Renderer(m, height=body_h, width=FRAME_W)
    col_swing = np.array([0.82, 0.28, 0.35, 1.0])
    col_bal = np.array([0.13, 0.56, 0.33, 1.0])

    pil_frames = []
    ts_log, q2_log = [], []
    t_end = float(target_times[-1]) + 0.05
    t = 0.0
    k = 0
    while t <= t_end:
        q1_true, q2_true = float(d.qpos[qa]), float(d.qpos[qp])
        q1m = round((q1_true + rng.normal(0.0, 0.4 * lsb1)) / lsb1) * lsb1
        q2m = round((q2_true + rng.normal(0.0, 0.5 * lsb2)) / lsb2) * lsb2

        if k > 0:
            al = 1.0 - math.exp(-TWO_PI * vel_fc * dt_ctrl)
            v1 += al * ((q1m - prev_q1) / dt_ctrl - v1)
            v2 += al * ((q2m - prev_q2) / dt_ctrl - v2)
        prev_q1, prev_q2 = q1m, q2m
        dm = wrap_pi(q2m - math.pi)
        dwell = (t - t_mode) >= min_dwell

        if (
            mode == "SWING_UP" and dwell
            and abs(dm) < catch_rad and abs(v2) < catch_rate
            and abs(q1m) < catch_arm and abs(v1) < catch_arm_rate
        ):
            mode = "LQR_BALANCE"
            t_mode = t
            q1_eq = q1m
            uc1 = uc2 = ua1 = ua2 = u_sent
            events.append((t, mode, math.degrees(dm)))
        elif mode == "LQR_BALANCE" and dwell and (abs(dm) > drop_rad or abs(q1m) > cmd_lim * 0.92):
            mode = "SWING_UP"
            t_mode = t
            pll_th = pll_v2f = 0.0
            pll_t0 = t
            uc1 = uc2 = ua1 = ua2 = u_sent
            events.append((t, mode, math.degrees(dm)))

        E = 0.5 * v2 * v2 + w2 * (1.0 - math.cos(q2m))
        al_p = 1.0 - math.exp(-TWO_PI * pump_fc * dt_ctrl)

        if mode == "LQR_BALANCE":
            se = arm_return * dt_ctrl
            q1_eq -= max(-se, min(se, q1_eq))
            x = np.array([q1m - q1_eq, dm, v1, v2, uc1 - q1_eq, uc2 - q1_eq])
            uc0 = max(-cmd_lim, min(cmd_lim, uc1 - float(K @ x)))
            ua0 = b0 * uc0 + b1 * uc1 + b2 * uc2 - a1 * ua1 - a2 * ua2
            uc2, uc1 = uc1, uc0
            ua2, ua1 = ua1, ua0
            slew = cmd_slew * dt_ctrl
            u_sent = max(-cmd_lim, min(cmd_lim, u_sent + max(-slew, min(slew, ua0 - u_sent))))
        else:
            pll_v2f += al_p * (v2 - pll_v2f)
            q2w = wrap_pi(q2m)
            e_norm = min(0.95, E / (2.0 * w2))
            w_inst = wn * (1.0 - 0.25 * e_norm)
            p_err = wrap_pi(math.atan2(q2w, pll_v2f / wn) - pll_th) if (E > 3.0 and abs(q2w) < 2.5) else 0.0
            pll_th += dt_ctrl * (w_inst + pump_gain * p_err)
            ramp = min(1.0, (t - pll_t0) / 0.30)
            e_fac = max(0.0, min(1.0, (E_up - E) / (pump_band * E_up)))
            su_raw = pump_amp * ramp * e_fac * math.cos(pll_th) * math.cos(q2m)
            slew = cmd_slew * dt_ctrl
            uc0 = uc1 + max(-slew, min(slew, su_raw - uc1))
            ua0 = b0 * uc0 + b1 * uc1 + b2 * uc2 - a1 * ua1 - a2 * ua2
            uc2, uc1 = uc1, uc0
            ua2, ua1 = ua1, ua0
            u_sent = max(-cmd_lim, min(cmd_lim, ua0))

        ts_log.append(t)
        q2_log.append(q2_true)

        while next_frame < N_FRAMES_SYNC and t >= target_times[next_frame] - 0.5 * dt_ctrl:
            m.geom_rgba[g_pen] = col_bal if mode == "LQR_BALANCE" else col_swing
            renderer.update_scene(d, camera="front_rig")
            body_im = Image.fromarray(renderer.render())
            full_im = draw_header(body_im, "MuJoCo 3D", mode, float(target_times[next_frame]), q2_true)
            pil_frames.append(full_im.quantize(colors=128, method=Image.Quantize.MEDIANCUT))
            next_frame += 1

        for _ in range(n_sub):
            u_buf.append(u_sent)
            u_eff = u_buf.pop(0)
            tau = kp_s * (u_eff - float(d.qpos[qa])) - kd_eff * float(d.qvel[va])
            d.ctrl[0] = max(-0.45, min(0.45, tau))
            mujoco.mj_step(m, d)

        t += dt_ctrl
        k += 1

    renderer.close()

    ts_arr, q2_arr = np.array(ts_log), np.array(q2_log)
    sel = ts_arr >= 5.0
    dm_ss = np.array([math.degrees(wrap_pi(a - math.pi)) for a in q2_arr[sel]])
    print(f"MuJoCo 3D events: {[(round(e[0], 2), e[1], round(e[2], 1)) for e in events]}")
    print(f"MuJoCo 3D steady-state (t>=5s): delta RMS = {np.sqrt(np.mean(dm_ss**2)):.2f} deg")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    pil_frames[0].save(
        out_path,
        save_all=True,
        append_images=pil_frames[1:],
        duration=int(round(1000.0 / FPS_SYNC)),
        loop=0,
        optimize=True,
    )
    print(f"Saved {out_path} ({out_path.stat().st_size / 1e6:.2f} MB, {len(pil_frames)} frames)")


if __name__ == "__main__":
    simulate_and_render(
        REPO / "mujoco" / "rz42_hardware_matched.xml",
        REPO / "hardware" / "upright_config.json",
        REPO / "results" / "demo_swingup.gif",
    )
