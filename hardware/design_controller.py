#!/usr/bin/env python3
"""Reproducible synthesis & robustness verification for the Sim-to-Real upright LQR controller.

Builds the exact 6-state fractional-delay Δu-augmented upright model on top of the
4-state position-servo model from `control/models.py`, synthesizes the discrete-time LQR
gain K, pairs it with the 22 Hz broad biquad notch (`Q = 0.60`), and verifies exact
12-state closed-loop spectral radius (including the dirty-derivative velocity filter)
across a wide uncertainty box of (ws, zeta, tau, kappa).

Usage:
    python hardware/design_controller.py
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import numpy as np
from scipy.linalg import expm, solve_discrete_are

TWO_PI = 2.0 * math.pi


def build_fractional_delay_du_model(
    omega2: float, kappa: float, beta: float, ws: float, zeta: float, Ts: float, tau_s: float
):
    """Exact ZOH discretization of the 4-state upright position-servo model with pure delay tau_s
    and command-increment input du_k = uc_k - uc_{k-1}.

    For Ts < tau_s <= 2*Ts (the real hardware regime, Ts = 10 ms, tau_s ~ 12-14 ms):
      State: x = [q1, delta, qd1, qd2, uc_{k-1}, uc_{k-2}]
      Input: du_k = uc_k - uc_{k-1}
    """
    A4 = np.array([
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [-ws * ws, 0.0, -2.0 * zeta * ws, 0.0],
        [-kappa * ws * ws, omega2, -2.0 * kappa * zeta * ws, -beta],
    ])
    B4 = np.array([[0.0], [0.0], [ws * ws], [kappa * ws * ws]])

    def c2d(dt: float):
        if dt <= 1e-12:
            return np.eye(4), np.zeros((4, 1))
        M = expm(np.block([[A4, B4], [np.zeros((1, 5))]]) * dt)
        return M[:4, :4], M[:4, 4:5]

    if tau_s <= Ts + 1e-12:
        t1 = max(0.0, min(Ts, tau_s))
        A1, B1 = c2d(t1)
        A2, B2 = c2d(Ts - t1)
        Aa = np.zeros((5, 5))
        Ba = np.zeros((5, 1))
        Aa[:4, :4] = A2 @ A1
        Aa[:4, 4:5] = A2 @ B1 + B2
        Aa[4, 4] = 1.0
        Ba[:4, 0:1] = B2
        Ba[4, 0] = 1.0
        return Aa, Ba

    t1 = max(0.0, min(Ts, tau_s - Ts))
    A1, B1 = c2d(t1)
    A2, B2 = c2d(Ts - t1)
    Aa = np.zeros((6, 6))
    Ba = np.zeros((6, 1))
    Aa[:4, :4] = A2 @ A1
    Aa[:4, 4:5] = B2
    Aa[:4, 5:6] = A2 @ B1
    Aa[4, 4] = 1.0
    Ba[4, 0] = 1.0
    Aa[5, 4] = 1.0
    return Aa, Ba


def design_biquad_notch(f0_hz: float = 22.0, Q: float = 0.6, fs: float = 100.0):
    """2nd-order digital notch filter [b0, b1, b2, a1, a2] with exact unity DC gain."""
    w0 = TWO_PI * f0_hz / fs
    c = math.cos(w0)
    s = math.sin(w0)
    alpha = s / (2.0 * Q)
    b0, b1, b2 = 1.0, -2.0 * c, 1.0
    a0, a1, a2 = 1.0 + alpha, -2.0 * c, 1.0 - alpha
    return [b0 / a0, b1 / a0, b2 / a0, a1 / a0, a2 / a0]


def closed_loop_12state_eigs(K, notch, vel_fc, *, ws, zeta, tau_s, kappa, omega2=156.6, beta=2.59, Ts=0.010):
    """Exact 12-state discrete closed-loop eigenvalues including dirty-derivative estimator,
    delay-augmented LQR, 22 Hz biquad notch, and fractional transport delay."""
    A4 = np.array([
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [-ws * ws, 0.0, -2.0 * zeta * ws, 0.0],
        [-kappa * ws * ws, omega2, -2.0 * kappa * zeta * ws, -beta],
    ])
    B4 = np.array([[0.0], [0.0], [ws * ws], [kappa * ws * ws]])

    def c2d(dt: float):
        if dt <= 1e-12:
            return np.eye(4), np.zeros((4, 1))
        M = expm(np.block([[A4, B4], [np.zeros((1, 5))]]) * dt)
        return M[:4, :4], M[:4, 4:5]

    alpha = 1.0 - math.exp(-TWO_PI * vel_fc * Ts)
    rv1 = np.zeros(12); rv1[0] = alpha / Ts; rv1[4] = -alpha / Ts; rv1[6] = 1.0 - alpha
    rv2 = np.zeros(12); rv2[1] = alpha / Ts; rv2[5] = -alpha / Ts; rv2[7] = 1.0 - alpha
    ruc = np.zeros(12)
    ruc[0] = -K[0]; ruc[1] = -K[1]
    ruc += -K[2] * rv1 - K[3] * rv2
    ruc[8] = 1.0 - K[4]; ruc[9] = -K[5]

    b0, b1, b2, a1, a2 = notch
    rua = b0 * ruc
    rua[8] += b1; rua[9] += b2; rua[10] += -a1; rua[11] += -a2

    F = np.zeros((12, 12))
    if tau_s <= Ts:
        A1, B1 = c2d(tau_s); A2, B2 = c2d(Ts - tau_s)
        F[:4, :4] = A2 @ A1
        F[:4, 10] += (A2 @ B1)[:, 0]
        F[:4, :] += B2 @ rua[None, :]
    else:
        t1 = min(Ts, tau_s - Ts)
        A1, B1 = c2d(t1); A2, B2 = c2d(Ts - t1)
        F[:4, :4] = A2 @ A1
        F[:4, 10] += B2[:, 0]
        F[:4, 11] += (A2 @ B1)[:, 0]

    F[4, 0] = 1.0; F[5, 1] = 1.0
    F[6, :] = rv1; F[7, :] = rv2
    F[8, :] = ruc; F[9, 8] = 1.0
    F[10, :] = rua; F[11, 10] = 1.0

    eigs = np.linalg.eigvals(F)
    mags = np.abs(eigs)
    i = int(np.argmax(mags))
    hf = max((float(abs(e)) for e in eigs if abs(np.angle(e)) / (TWO_PI * Ts) > 10.0), default=0.0)
    return float(mags[i]), abs(np.angle(eigs[i])) / (TWO_PI * Ts), hf


def main():
    Ts = 0.010
    Aa, Ba = build_fractional_delay_du_model(
        omega2=156.6, kappa=0.95, beta=2.59, ws=140.0, zeta=0.12, Ts=Ts, tau_s=0.014
    )
    Q = np.diag([40.0, 400.0, 1.0, 4.0, 5.0, 5.0])
    R = np.array([[400000.0]])
    P = solve_discrete_are(Aa, Ba, Q, R)
    K = np.linalg.solve(R + Ba.T @ P @ Ba, Ba.T @ P @ Aa).ravel()
    notch = design_biquad_notch(f0_hz=22.0, Q=0.6, fs=100.0)

    print("Synthesized 6-state delay-augmented Δu-LQR K:")
    print("  K     =", [round(float(v), 5) for v in K])
    print("  notch =", [round(float(v), 6) for v in notch])

    print("\n12-state closed-loop robustness check (with 22 Hz dirty-derivative estimator):")
    corners = [
        ("Nominal A1",     150, 0.17, 0.012, 0.83),
        ("Underdamped A3", 140, 0.10, 0.012, 0.98),
        ("Very low zeta",  130, 0.06, 0.012, 0.98),
        ("Extreme zeta",   140, 0.05, 0.012, 0.95),
        ("High kappa",     140, 0.08, 0.012, 1.25),
        ("Low kappa",      150, 0.15, 0.012, 0.70),
        ("Long delay 18ms",150, 0.12, 0.018, 0.95),
        ("Short delay 8ms",130, 0.12, 0.008, 0.83),
        ("Soft servo",     105, 0.50, 0.012, 0.83),
    ]
    all_stable = True
    for label, ws, z, tau, kap in corners:
        rho, fhz, hf = closed_loop_12state_eigs(K, notch, 22.0, ws=ws, zeta=z, tau_s=tau, kappa=kap)
        all_stable = all_stable and (rho < 1.0)
        print(f"  {label:16s} (ws={ws:3d}, z={z:.2f}, tau={tau*1000:2.0f}ms, k={kap:.2f}) -> rho={rho:.4f} (@{fhz:4.1f}Hz)  HF_max={hf:.4f}")

    cfg_path = Path(__file__).resolve().parent / "upright_config.json"
    if cfg_path.exists():
        cfg = json.loads(cfg_path.read_text(encoding="utf-8"))
        k_diff = float(np.max(np.abs(np.array(cfg["K"]) - K)))
        n_diff = float(np.max(np.abs(np.array(cfg["cmd_notch"]) - np.array(notch))))
        print(f"\nMatches hardware/upright_config.json: max |ΔK|={k_diff:.2e}, max |Δnotch|={n_diff:.2e}")
    assert all_stable, "Unstable corner detected!"
    print("ALL CORNERS STRICTLY STABLE (rho < 1.0).")


if __name__ == "__main__":
    main()
