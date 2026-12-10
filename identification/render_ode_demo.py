#!/usr/bin/env python3
"""Render a clean 3-D Matplotlib GIF of the analytical Kane ODE model (swing-up + LQR).

Uses the exact encoder-only nonlinear pendulum equation derived in `01_kane_model.ipynb`
coupled to the real identified position-servo + transport-delay dynamics, and saves
`results/kane_ode_sim.gif` matching the aspect ratio of the MuJoCo and hardware GIFs.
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
from PIL import Image

REPO = Path(__file__).resolve().parent.parent
TWO_PI = 2.0 * math.pi


def wrap_pi(a: float) -> float:
    return (a + math.pi) % TWO_PI - math.pi


def simulate_kane_ode(cfg: dict, duration_s: float = 7.5):
    """Integrate the nonlinear Kane pendulum ODE + loaded position servo with PLL swing-up & notched LQR."""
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

    dt_ctrl = 0.011
    dt_sub = 0.001
    delay_steps = max(1, int(round(tau_s / dt_sub)))

    q1 = q2 = qd1 = qd2 = 0.0
    u_buf = [0.0] * delay_steps
    uc1 = uc2 = ua1 = ua2 = u_sent = q1_eq = 0.0
    prev_q1 = prev_q2 = v1 = v2 = 0.0
    pll_th = pll_v2f = pll_t0 = 0.0
    mode = "SWING_UP"
    t_mode = -1e9
    wn = math.sqrt(w2)

    ws2 = ws * ws
    two_z_ws = 2.0 * zeta * ws
    half = 0.5 * dt_sub
    sixth = dt_sub / 6.0

    ts, q1s, q2s, modes = [], [], [], []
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
        elif mode == "LQR_BALANCE" and dwell and (abs(dm) > drop_rad or abs(q1) > cmd_lim * 0.92):
            mode = "SWING_UP"
            t_mode = t
            pll_th = pll_v2f = 0.0
            pll_t0 = t
            uc1 = uc2 = ua1 = ua2 = u_sent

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

        n_sub = int(round(dt_ctrl / dt_sub))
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

    return np.array(ts), np.array(q1s), np.array(q2s), modes


def render_gif(out_path: Path, cfg_path: Path):
    cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
    ts, q1s, q2s, modes = simulate_kane_ode(cfg, duration_s=10.0)

    # Exact geometry matching 01_kane_model.ipynb cell 44 (meters)
    r_val = 0.055
    L_arm = 0.060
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

    # Precompute smooth 90 Hz tip trajectory for silky-smooth trail arcs
    all_tips = np.array([geom(q1s[i], q2s[i])[2] for i in range(len(ts))])

    # Render at 15 fps (~150 frames), 360x427 px matching MuJoCo demo_swingup.gif
    target_times = np.arange(0.0, ts[-1], 1.0 / 15.0)
    indices = [int(np.argmin(np.abs(ts - tt))) for tt in target_times]

    fig = plt.figure(figsize=(3.6, 4.27), dpi=100, facecolor="#f8f9fa")
    ax3 = fig.add_subplot(111, projection="3d", facecolor="#f8f9fa")
    fig.subplots_adjust(left=0.0, right=1.0, bottom=0.02, top=0.90)

    lim = 0.105
    ax3.set_xlim(-lim, lim)
    ax3.set_ylim(-lim, lim)
    ax3.set_zlim(-0.095, 0.115)
    ax3.set_box_aspect([1.0, 1.0, 1.05])
    ax3.view_init(elev=22, azim=-52)
    ax3.set_xlabel("x (m)", fontsize=7, labelpad=-2)
    ax3.set_ylabel("y (m)", fontsize=7, labelpad=-2)
    ax3.set_zlabel("z (m)", fontsize=7, labelpad=-2)
    ax3.tick_params(labelsize=6, pad=-2)

    # Static motor pedestal / shaft
    theta_c = np.linspace(0, TWO_PI, 40)
    ax3.plot(0.028 * np.cos(theta_c), 0.028 * np.sin(theta_c), np.full_like(theta_c, -0.09), color="#888", lw=1.2, alpha=0.5)
    ax3.plot([0, 0], [0, 0], [-0.09, 0.0], color="#6c757d", lw=7, alpha=0.6)

    trail_line, = ax3.plot([], [], [], "-", color="#d1495b", lw=1.2, alpha=0.35)
    arm_line, = ax3.plot([], [], [], "-", color="#2a6fdb", lw=5.5, solid_capstyle="round")
    pen_line, = ax3.plot([], [], [], "o-", color="#d1495b", lw=3.2, markersize=6, solid_capstyle="round")
    title = fig.suptitle("", fontsize=9.5, fontweight="bold", y=0.965)
    badge = ax3.text2D(0.04, 0.92, "", transform=ax3.transAxes, fontsize=8, family="monospace")

    pil_frames = []
    for idx in indices:
        q1v, q2v, m = q1s[idx], q2s[idx], modes[idx]
        end_, piv_, tip_ = geom(q1v, q2v)
        i0 = max(0, idx - 36)  # ~0.4 s smooth trail
        th = all_tips[i0 : idx + 1]
        trail_line.set_data(th[:, 0], th[:, 1])
        trail_line.set_3d_properties(th[:, 2])
        arm_line.set_data([0.0, end_[0]], [0.0, end_[1]])
        arm_line.set_3d_properties([0.0, end_[2]])
        pen_line.set_data([piv_[0], tip_[0]], [piv_[1], tip_[1]])
        pen_line.set_3d_properties([piv_[2], tip_[2]])

        delta_deg = math.degrees(wrap_pi(q2v - math.pi))
        if m == "LQR_BALANCE":
            title.set_text("Kane ODE Simulation — LQR BALANCE")
            title.set_color("#1b7f4b")
            badge.set_text(f"t={ts[idx]:4.2f}s  δ={delta_deg:+5.1f}°")
        else:
            title.set_text("Kane ODE Simulation — SWING-UP")
            title.set_color("#2a6fdb")
            badge.set_text(f"t={ts[idx]:4.2f}s  q2={math.degrees(wrap_pi(q2v)):+5.0f}°")

        fig.canvas.draw()
        rgba = np.asarray(fig.canvas.buffer_rgba())
        pil_frames.append(Image.fromarray(rgba[:, :, :3]).quantize(colors=96, method=Image.Quantize.MEDIANCUT))

    plt.close(fig)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    pil_frames[0].save(
        out_path,
        save_all=True,
        append_images=pil_frames[1:],
        duration=67,
        loop=0,
        optimize=True,
    )
    print(f"Saved {out_path} ({out_path.stat().st_size / 1e6:.2f} MB, {len(pil_frames)} frames)")


if __name__ == "__main__":
    render_gif(REPO / "results" / "kane_ode_sim.gif", REPO / "hardware" / "upright_config.json")
