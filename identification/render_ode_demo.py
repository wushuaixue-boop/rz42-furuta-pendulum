#!/usr/bin/env python3
"""Render a synchronized 3-D Matplotlib GIF of the analytical Kane ODE model.

Uses the exact encoder-only nonlinear pendulum equation derived in
`01_kane_model.ipynb` coupled to the identified real-hardware PD42S1 position
servo and transport delay, driven by the exact controller in
`hardware/upright_config.json` (90 Hz notched delay-augmented du-LQR + PLL
swing-up). Output (`results/kane_ode_sim.gif`) is time- and camera-synchronized
with `results/demo_swingup.gif` (MuJoCo) and `results/real_hardware_demo.gif`.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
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
            "C:/Windows/Fonts/segoeui.ttf" if not bold else "C:/Windows/Fonts/segoeuib.ttf",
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
    # Left color pill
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


def simulate_kane_ode(cfg: dict, duration_s: float = 12.6, dt_ctrl: float = 0.01115):
    """Integrate the nonlinear Kane pendulum ODE + loaded position servo with the exact hardware controller."""
    plant = cfg["identified_plant"]
    w2 = float(plant["omega2"])
    kappa = float(plant["kappa"])
    beta = float(plant["beta"])
    phi = float(plant["phi"])
    rho = 0.96
    ws = float(plant["ws_rad_s"])
    zeta = float(plant["zeta"])
    tau_s = float(plant["tau_s"])

    K = np.asarray(cfg["K"], dtype=float)
    b0, b1, b2, a1, a2 = [float(v) for v in cfg["cmd_notch"]]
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

    dt_sub = 0.001
    delay_steps = max(1, int(round(tau_s / dt_sub)))
    n_sub = int(round(dt_ctrl / dt_sub))

    # Exact initial rest pose from real hardware preflight (q1 = 0, q2 = +0.66 deg)
    q1 = 0.0
    q2 = math.radians(0.66)
    qd1 = qd2 = 0.0
    u_buf = [0.0] * delay_steps
    uc1 = uc2 = ua1 = ua2 = u_sent = q1_eq = 0.0
    prev_q1, prev_q2 = q1, q2
    v1 = v2 = 0.0
    pll_th = pll_v2f = pll_t0 = 0.0
    mode = "SWING_UP"
    t_mode = -1e9
    wn = math.sqrt(w2)

    ws2 = ws * ws
    two_z_ws = 2.0 * zeta * ws
    half = 0.5 * dt_sub
    sixth = dt_sub / 6.0

    ts, q1s, q2s, modes, events = [], [], [], [], []
    t = 0.0
    k = 0
    while t <= duration_s:
        if k > 0:
            al = 1.0 - math.exp(-TWO_PI * vel_fc * dt_ctrl)
            v1 += al * ((q1 - prev_q1) / dt_ctrl - v1)
            v2 += al * ((q2 - prev_q2) / dt_ctrl - v2)
        prev_q1, prev_q2 = q1, q2
        dm = wrap_pi(q2 - math.pi)
        dwell = (t - t_mode) >= min_dwell

        if (
            mode == "SWING_UP" and dwell
            and abs(dm) < catch_rad and abs(v2) < catch_rate
            and abs(q1) < catch_arm and abs(v1) < catch_arm_rate
        ):
            mode = "LQR_BALANCE"
            t_mode = t
            q1_eq = q1
            uc1 = uc2 = ua1 = ua2 = u_sent
            events.append((t, mode, math.degrees(dm)))
        elif mode == "LQR_BALANCE" and dwell and (abs(dm) > drop_rad or abs(q1) > cmd_lim * 0.92):
            mode = "SWING_UP"
            t_mode = t
            pll_th = pll_v2f = 0.0
            pll_t0 = t
            uc1 = uc2 = ua1 = ua2 = u_sent
            events.append((t, mode, math.degrees(dm)))

        E = 0.5 * v2 * v2 + w2 * (1.0 - math.cos(q2))
        al_p = 1.0 - math.exp(-TWO_PI * pump_fc * dt_ctrl)

        if mode == "LQR_BALANCE":
            se = arm_return * dt_ctrl
            q1_eq -= max(-se, min(se, q1_eq))
            x = np.array([q1 - q1_eq, dm, v1, v2, uc1 - q1_eq, uc2 - q1_eq])
            uc0 = max(-cmd_lim, min(cmd_lim, uc1 - float(K @ x)))
            ua0 = b0 * uc0 + b1 * uc1 + b2 * uc2 - a1 * ua1 - a2 * ua2
            uc2, uc1 = uc1, uc0
            ua2, ua1 = ua1, ua0
            slew = cmd_slew * dt_ctrl
            u_sent = max(-cmd_lim, min(cmd_lim, u_sent + max(-slew, min(slew, ua0 - u_sent))))
        else:
            pll_v2f += al_p * (v2 - pll_v2f)
            q2w = wrap_pi(q2)
            e_norm = min(0.95, E / (2.0 * w2))
            w_inst = wn * (1.0 - 0.25 * e_norm)
            if E > 3.0 and abs(q2w) < 2.5:
                p_err = wrap_pi(math.atan2(q2w, pll_v2f / wn) - pll_th)
            else:
                p_err = 0.0
            pll_th += dt_ctrl * (w_inst + pump_gain * p_err)
            ramp = min(1.0, (t - pll_t0) / 0.30)
            e_fac = max(0.0, min(1.0, (E_up - E) / (pump_band * E_up)))
            su_raw = pump_amp * ramp * e_fac * math.cos(pll_th) * math.cos(q2)
            slew = cmd_slew * dt_ctrl
            uc0 = uc1 + max(-slew, min(slew, su_raw - uc1))
            ua0 = b0 * uc0 + b1 * uc1 + b2 * uc2 - a1 * ua1 - a2 * ua2
            uc2, uc1 = uc1, uc0
            ua2, ua1 = ua1, ua0
            u_sent = max(-cmd_lim, min(cmd_lim, ua0))

        ts.append(t)
        q1s.append(q1)
        q2s.append(q2)
        modes.append(mode)

        for _ in range(n_sub):
            u_buf.append(u_sent)
            u_eff = u_buf.pop(0)

            def acc(q1v, q2v, qd1v, qd2v):
                a1v = ws2 * (u_eff - q1v) - two_z_ws * qd1v
                a2v = (
                    -kappa * math.cos(q2v) * a1v
                    + rho * math.sin(q2v) * math.cos(q2v) * qd1v * qd1v
                    - w2 * math.sin(q2v)
                    - beta * qd2v
                    - phi * math.tanh(qd2v * 20.0)
                )
                return a1v, a2v

            a1_1, a2_1 = acc(q1, q2, qd1, qd2)
            q1_2, q2_2, qd1_2, qd2_2 = q1 + half * qd1, q2 + half * qd2, qd1 + half * a1_1, qd2 + half * a2_1
            a1_2, a2_2 = acc(q1_2, q2_2, qd1_2, qd2_2)
            q1_3, q2_3, qd1_3, qd2_3 = q1 + half * qd1_2, q2 + half * qd2_2, qd1 + half * a1_2, qd2 + half * a2_2
            a1_3, a2_3 = acc(q1_3, q2_3, qd1_3, qd2_3)
            q1_4, q2_4, qd1_4, qd2_4 = q1 + dt_sub * qd1_3, q2 + dt_sub * qd2_3, qd1 + dt_sub * a1_3, qd2 + dt_sub * a2_3
            a1_4, a2_4 = acc(q1_4, q2_4, qd1_4, qd2_4)

            q1 += sixth * (qd1 + 2 * qd1_2 + 2 * qd1_3 + qd1_4)
            q2 += sixth * (qd2 + 2 * qd2_2 + 2 * qd2_3 + qd2_4)
            qd1 += sixth * (a1_1 + 2 * a1_2 + 2 * a1_3 + a1_4)
            qd2 += sixth * (a2_1 + 2 * a2_2 + 2 * a2_3 + a2_4)

        t += dt_ctrl
        k += 1

    return np.array(ts), np.array(q1s), np.array(q2s), modes, events


def render_gif(out_path: Path, cfg_path: Path):
    cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    ts, q1s, q2s, modes, events = simulate_kane_ode(cfg, duration_s=T_START_SYNC + DURATION_SYNC + 0.1)

    sel = ts >= 5.0
    dm_ss = np.array([math.degrees(wrap_pi(a - math.pi)) for a in q2s[sel]])
    print(f"Kane ODE events: {[(round(e[0], 2), e[1], round(e[2], 1)) for e in events]}")
    print(f"Kane ODE steady-state (t>=5s): delta RMS = {np.sqrt(np.mean(dm_ss**2)):.2f} deg")

    # Exact geometry matching 01_kane_model.ipynb cell 44 (meters)
    r_val = 0.0564
    L_arm = 0.062
    h_val = 0.0
    L_tip = 0.080

    def geom(q1v, q2v):
        ax_ = np.array([math.cos(q1v), math.sin(q1v), 0.0])
        ay_ = np.array([-math.sin(q1v), math.cos(q1v), 0.0])
        az_ = np.array([0.0, 0.0, 1.0])
        end_ = L_arm * ax_ + h_val * az_
        piv_ = r_val * ax_ + h_val * az_
        bz_ = -math.sin(q2v) * ay_ + math.cos(q2v) * az_
        tip_ = piv_ - L_tip * bz_
        return end_, piv_, tip_

    all_tips = np.array([geom(q1s[i], q2s[i])[2] for i in range(len(ts))])
    target_times = T_START_SYNC + np.arange(N_FRAMES_SYNC) / float(FPS_SYNC)
    indices = [int(np.argmin(np.abs(ts - tt))) for tt in target_times]

    body_h = FRAME_H - HEADER_H
    fig = plt.figure(figsize=(FRAME_W / 100.0, body_h / 100.0), dpi=100, facecolor="#f4f6f9")
    ax3 = fig.add_subplot(111, projection="3d", facecolor="#f4f6f9")
    fig.subplots_adjust(left=-0.03, right=1.01, bottom=0.01, top=1.02)

    lim = 0.105
    ax3.set_xlim(-lim, lim)
    ax3.set_ylim(-lim, lim)
    ax3.set_zlim(-0.095, 0.105)
    ax3.set_box_aspect([1.0, 1.0, 1.0])
    # Front-left perspective matching the real hardware camera (+q1 & +q2 both move left -> right)
    ax3.view_init(elev=15, azim=-17)
    ax3.set_xticks([-0.1, 0.0, 0.1])
    ax3.set_yticks([-0.1, 0.0, 0.1])
    ax3.set_zticks([-0.08, 0.0, 0.08])
    ax3.set_xlabel("x (m)", fontsize=7, labelpad=-4)
    ax3.set_ylabel("y (m)", fontsize=7, labelpad=-4)
    ax3.set_zlabel("z (m)", fontsize=7, labelpad=-4)
    ax3.tick_params(labelsize=6, pad=-2)

    # Static motor cylinder outline matching RZ42 base geometry
    theta_c = np.linspace(0, TWO_PI, 40)
    r_base = 0.042
    ax3.plot(r_base * np.cos(theta_c), r_base * np.sin(theta_c), np.full_like(theta_c, -0.090), color="#6c757d", lw=1.1, alpha=0.45)
    ax3.plot(r_base * np.cos(theta_c), r_base * np.sin(theta_c), np.full_like(theta_c, -0.008), color="#6c757d", lw=1.1, alpha=0.55)
    ax3.plot([0, 0], [0, 0], [-0.090, 0.0], color="#495057", lw=7, alpha=0.55)

    trail_line, = ax3.plot([], [], [], "-", color="#d1495b", lw=1.2, alpha=0.35)
    arm_line, = ax3.plot([], [], [], "-", color="#2a6fdb", lw=5.5, solid_capstyle="round")
    pen_line, = ax3.plot([], [], [], "o-", color="#d1495b", lw=3.2, markersize=7, solid_capstyle="round")

    pil_frames = []
    for k_f, idx in enumerate(indices):
        q1v, q2v, m = q1s[idx], q2s[idx], modes[idx]
        end_, piv_, tip_ = geom(q1v, q2v)
        i0 = max(0, idx - 32)
        th = all_tips[i0 : idx + 1]
        col = "#1b7f4b" if m == "LQR_BALANCE" else "#d1495b"
        trail_line.set_color(col)
        pen_line.set_color(col)
        trail_line.set_data(th[:, 0], th[:, 1])
        trail_line.set_3d_properties(th[:, 2])
        arm_line.set_data([0.0, end_[0]], [0.0, end_[1]])
        arm_line.set_3d_properties([0.0, end_[2]])
        pen_line.set_data([piv_[0], tip_[0]], [piv_[1], tip_[1]])
        pen_line.set_3d_properties([piv_[2], tip_[2]])

        fig.canvas.draw()
        rgba = np.asarray(fig.canvas.buffer_rgba())
        body_im = Image.fromarray(rgba[:, :, :3])
        full_im = draw_header(body_im, "Kane ODE", m, float(target_times[k_f]), q2v)
        pil_frames.append(full_im.quantize(colors=96, method=Image.Quantize.MEDIANCUT))

    plt.close(fig)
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
    render_gif(REPO / "results" / "kane_ode_sim.gif", REPO / "hardware" / "upright_config.json")
