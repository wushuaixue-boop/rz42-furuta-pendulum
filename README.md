# RZ42 Furuta Pendulum — From Kane Dynamics & MuJoCo to Real-Hardware Sim-to-Real

An open-source rotary inverted pendulum (Furuta pendulum) built with a **3D-printed chassis**, a **42 mm closed-loop stepper** (position-command interface), a **608ZZ pendulum bearing**, and an **AS5600 magnetic encoder** — covering the complete end-to-end pipeline from **symbolic Kane dynamics** and **encoder-only parameter identification** to **MuJoCo simulation** and **2-minute continuous autonomous swing-up & upright balance on real hardware**.

| 1. Analytical Kane ODE (Matplotlib) | 2. MuJoCo 3D Rigid-Body Physics | 3. Real Physical Hardware (Autonomous) |
| :---: | :---: | :---: |
| ![Kane ODE simulation](results/kane_ode_sim.gif) | ![MuJoCo simulation](results/demo_swingup.gif) | ![Real hardware autonomous swing-up and balance](results/real_hardware_demo.gif) |
| Catches at **`3.11 s`**, holds upright (`1.93°` stiction RMS) | Catches at **`3.77 s`**, holds upright (`0.16°` RMS) | Catches at **`7.28 s`**, holds **`117.7 s`** (`1.03°` RMS) |

> **One Unified Parameter Set — Time- & Camera-Synchronized Comparison.** All three animations above run the **exact same identified physical plant parameters** ($\omega^2 = 156.6$, $\kappa = 0.90$, $\beta = 2.59$, $\phi = 5.28$, loaded servo $\omega_s = 140\text{ rad/s}$, $\zeta = 0.12$, $\tau = 12\text{ ms}$) and the **exact same 90 Hz controller** ([`hardware/upright_config.json`](hardware/upright_config.json): 6-state notched $\Delta u$-LQR + 48° PLL swing-up). Both simulations integrate freely from rest at $t = 0$ and are sliced to the exact `11.20 s` (`140` frames @ `12.5 fps`, `t = 0.97 s → 12.17 s`) window where the real-hardware video recording begins: at `t = 1.61 s`, all three reach the top within `10°` of one another (`154°` / `149°` / `144°`), and all three stabilize upright.

> **Credit.** This project is inspired by **[rotary-inverted-pendulum](https://github.com/ferrolho/rotary-inverted-pendulum) by Henrique Ferrolho** (MIT License). Taken or adapted from it: the overall rig concept and joint conventions, initial bearing-friction guesses, and the idea of fitting a simulator to bench measurements. The closed-loop stepper mechanical redesign, MuJoCo model, symbolic Kane derivation, encoder-only identification, and real-hardware Sim-to-Real control stack are original work here. See [`NOTICE.md`](NOTICE.md).

---

## Repository Layout

| Folder | Contents |
|---|---|
| [`cad/`](cad) | Printable & off-the-shelf STEP AP214 files (`step/`) and OpenCASCADE C++ generator (`generator/`). |
| [`identification/`](identification) | `01_kane_model.ipynb` (SymPy Kane derivation + 3D animation), `02_parameter_identification.ipynb` (encoder-only sysid), `03_evaluate_against_truth.ipynb` (benchmarking), `render_ode_demo.py` (reproduces GIF 1), `identified_parameters.json`, and `EXPERIMENT_PROTOCOL.md`. |
| [`mujoco/`](mujoco) | Nominal CAD model (`rz42_pendulum.xml`), sysid benchmark plant (`rz42_real_plant.xml`), real-hardware calibrated plant (`rz42_hardware_matched.xml`), synchronized GIF renderer (`render_mujoco_demo.py`), STL meshes, and experiment runners. |
| [`dataset/`](dataset) | Encoder-only simulation logs (`t, arm_cmd, q1_meas, q2_meas`) and bench measurements used by `02_parameter_identification.ipynb`. |
| [`control/`](control) | MuJoCo closed-loop position-command swing-up, discrete LQR, hybrid switching, live viewer (`control/viewer.py`), headless demo (`control/run_demo.py`), and automated validation suite (`control/validate.py`). |
| [`hardware/`](hardware) | Real-hardware Sim-to-Real stack: standalone Linux SBC real-time controller (`fast_furuta.py`), reproducible 6-state notched LQR synthesis (`design_controller.py`), identified hardware config (`upright_config.json`), and measured hardware plots (`hardware/results/`). |
| [`docs/`](docs) | [`DYNAMICS_AND_CONTROL.md`](docs/DYNAMICS_AND_CONTROL.md) (Kane's method → state space → LQR walkthrough) and [`CONTROL_REPORT.md`](docs/CONTROL_REPORT.md) (MuJoCo validation report). |
| [`results/`](results) | Showcase GIFs, MuJoCo demo plots/video (`demo_swingup_lqr.mp4`), and validation summary. |
| [`tools/`](tools) | Optional C MuJoCo batch runner (`mj_runner.c`) and headless replay renderer (`render_replay.c`). |

---

## 1. Dynamics Modeling

From [`identification/01_kane_model.ipynb`](identification/01_kane_model.ipynb) (explained step-by-step in [`docs/DYNAMICS_AND_CONTROL.md`](docs/DYNAMICS_AND_CONTROL.md)), the full 2-DOF Furuta equations in standard manipulator form $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + F(\dot{q}) = \tau$, with $q = [q_1\ \text{arm},\ q_2\ \text{pendulum}]^\top$, $q_2 = 0$ hanging down, and $\tau = [T, 0]^\top$, are:

$$M=\begin{bmatrix} J_0 + J_1\sin^2 q_2 & K\cos q_2\\ K\cos q_2 & J_2\end{bmatrix},\quad C\dot{q}=\begin{bmatrix}2J_1 \sin q_2\cos q_2\,\dot{q}_1\dot{q}_2 - K\sin q_2\,\dot{q}_2^2\\ -J_1\sin q_2\cos q_2\,\dot{q}_1^2\end{bmatrix},\quad G=\begin{bmatrix}0\\ G\sin q_2\end{bmatrix},\quad F=\begin{bmatrix} b_a\dot{q}_1 + F_a\tanh(\dot{q}_1/v_s)\\ b_p\dot{q}_2 + F_p\tanh(\dot{q}_2/v_s)\end{bmatrix}$$

### Why Encoder-Only Modeling Works Without Motor Torque
A closed-loop stepper in **position mode** accepts arm position targets $q_{1,\text{cmd}}$ and does not expose calibrated shaft torque. Dividing the pendulum row by $J_2$ eliminates the unidentifiable arm inertia $J_0$, arm friction $(b_a, F_a)$, and motor torque $T$ completely:

$$\ddot{q}_2 = -\kappa\cos(q_2)\ddot{q}_1 + \rho\sin(q_2)\cos(q_2)\dot{q}_1^2 - \omega^2\sin(q_2) - \beta\dot{q}_2 - \phi\tanh(\dot{q}_2/v_s)$$

Combined with an identified 2nd-order position-servo model for the stepper arm ($\ddot{q}_1 = \omega_s^2(q_{1,\text{cmd}} - q_1) - 2\zeta\omega_s\dot{q}_1$), linearizing about upright ($q_2 = \pi + \delta$) yields the exact 4-state upright control model ([`control/models.py`](control/models.py)):

$$\frac{d}{dt}\begin{bmatrix} q_1 \\ \delta \\ \dot{q}_1 \\ \dot{q}_2 \end{bmatrix} = \begin{bmatrix} 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \\ -\omega_s^2 & 0 & -2\zeta\omega_s & 0 \\ -\kappa\omega_s^2 & \omega^2 & -2\kappa\zeta\omega_s & -\beta \end{bmatrix}\begin{bmatrix} q_1 \\ \delta \\ \dot{q}_1 \\ \dot{q}_2 \end{bmatrix} + \begin{bmatrix} 0 \\ 0 \\ \omega_s^2 \\ \kappa\omega_s^2 \end{bmatrix} q_{1,\text{cmd}}$$

---

## 2. Parameter Identification (Simulation & Real Hardware)

The same encoder-only identification workflow ([`identification/02_parameter_identification.ipynb`](identification/02_parameter_identification.ipynb), [`identification/EXPERIMENT_PROTOCOL.md`](identification/EXPERIMENT_PROTOCOL.md)) works both on the hidden MuJoCo benchmark and on the physical rig:

1. **Free-decay experiment (motor off):** Identifies natural frequency $\omega^2 = G/J_2$ and bearing viscous/Coulomb friction $(\beta, \phi)$ from pendulum swings alone.
2. **Multisine arm excitation (motor active):** Jointly identifies the kinematic coupling gain $\kappa = K/J_2$ and the real loaded stepper servo dynamics $(\omega_s, \zeta, \tau)$.

### CAD vs. MuJoCo Benchmark vs. Real Physical Rig

| Parameter | Meaning | MuJoCo CAD Guess | MuJoCo Identified (`02` notebook) | Real Physical Hardware |
|---|---|---:|---:|---:|
| $\omega^2$ (`rad²/s²`) | Gravity stiffness ($f_n = \sqrt{\omega^2}/2\pi$) | `153.2` (`1.97 Hz`) | `148.3` (`-0.14%` err) | **`156.6`** (`1.992 Hz`, `0.315°` decay RMSE) |
| $\kappa$ | Arm-to-pendulum coupling gain | `0.970` | `0.945` (`+0.07%` err) | **`0.83–0.98`** (`R² = 0.917` multisine rollout) |
| $\beta$ (`s⁻¹`) | Pendulum viscous damping | `0.37` | `0.474` (`-0.02%` err) | **`2.59`** (~5.5× real bearing damping) |
| $\phi$ (`rad/s²`) | Pendulum Coulomb friction | `0.73` | `0.953` (`+0.5%` err) | **`5.28`** (`±1.93°` static deadband) |
| $\omega_s / 2\pi$, $\zeta$, $\tau$ | Loaded arm position servo | `15 Hz`, `0.80`, `0 ms` (placeholder) | `15 Hz`, `0.80`, `0 ms` | **`22–24 Hz`**, **`ζ ≈ 0.10–0.17`**, **`τ ≈ 12 ms`** |

In the MuJoCo benchmark, independent rollout validation improved from `83.9% → 99.3%` (multisine) and `58.9% → 98.6%` (free decay).

![MuJoCo identification validation](identification/figures/validation.png)

---

## 3. Bridging Sim-to-Real

When the simulation-tuned 4-state LQR (`ω_s = 15 Hz, ζ = 0.8, τ = 0`) was first deployed on the physical rig, it **caught upright immediately with the right sign** — validating the Kane dynamics model — and revealed four real-world hardware effects that had to be solved systematically:

### Barrier 1 — Real-Time Linux UART Latency (`tcdrain()` Jiffy Stall)
- **Problem:** Calling POSIX `tcdrain()` after every UART command stalls on Linux's 4 ms kernel timer tick, capping closed-loop rate below 50 Hz (too slow for the `τ_p = 80 ms` unstable pendulum time constant).
- **Fix ([`hardware/fast_furuta.py`](hardware/fast_furuta.py)):** Non-blocking UART I/O with explicit `≥ 2.5 ms` inter-command pacing, interleaving the `0.6 ms` AS5600 I²C read inside the mandatory driver gap, and anti-burst tick pacing (`dt` never compresses below `Ts`). Achieved steady **`89.7 Hz` (`dt p50 = 11.00 ms`, `p95 = 11.05 ms`)** with **`0` UART errors across `11,206` cycles**.

### Barrier 2 — Loaded Stepper `22–24 Hz` Resonance (`ζ ≈ 0.10–0.17`) + `12 ms` Delay
- **Problem:** With the physical arm + pendulum inertia mounted on the shaft, the PD42S1 internal position loop became strongly underdamped (`ω_s ≈ 140–150 rad/s`, `ζ ≈ 0.10–0.17`) with `~12 ms` total UART + firmware transport delay. The un-augmented 4-state LQR excited a `23.5 Hz` limit cycle (reproduced offline by our nonlinear model to `23.5 Hz` and `3.81°` sim vs `3.90°` real RMS).
- **Fix ([`hardware/design_controller.py`](hardware/design_controller.py), [`hardware/upright_config.json`](hardware/upright_config.json)):**
  1. **6-state fractional-delay Δu-LQR:** Augmented the exact 4-state Kane upright model with command-history states $x = [q_1 - q_{1,\text{eq}},\ \delta,\ \dot{q}_1,\ \dot{q}_2,\ u_{k-1} - q_{1,\text{eq}},\ u_{k-2} - q_{1,\text{eq}}]^\top$ and penalized input increments $\Delta u_k = u_k - u_{k-1}$ (`R_du = 400000`).
  2. **`22 Hz` broad digital biquad notch (`Q = 0.6`):** Attenuates the `16.7–24 Hz` servo resonance by `-8` to `-132 dB` while leaving the `2 Hz` pendulum pole virtually untouched (`-0.1 dB`, `-7.3°` phase).
  3. **Exact 12-state robustness audit:** Including the `22 Hz` dirty-derivative velocity estimator, closed-loop spectral radius stays strictly **`ρ ≤ 0.988`** across `ζ ∈ [0.05, 0.50]`, `κ ∈ [0.70, 1.25]`, and `τ ∈ [8, 18] ms`.

### Barrier 3 — 5.5× Real Bearing Friction During Swing-Up
- **Problem:** Real pivot friction (`φ = 5.28` vs `0.95` in sim) damped out low-gain linear pumping, while high-gain `tanh` pumping excited the `22 Hz` servo resonance (`7.6°` HF shaking).
- **Fix:** Kept the exact energy-injection physics $\dot{E} = -\kappa\dot{q}_2\cos(q_2)\ddot{q}_1$ ($E_{\text{up}} = 2\omega^2$), but replaced raw velocity feedback with a **phase-locked loop (PLL) resonant sinusoid** $u_{\text{raw}} = A\,e_{\text{fac}}(E)\cos(\theta_{\text{pll}})\cos(q_2)$ routed through slew limiting *before* the `22 Hz` notch. Swing-up roughness dropped `4.6×` with zero bus-voltage sag.

### Barrier 4 — Hardware Safety & Endurance Verification
- Clean motor disable (`0xFA 01`, never thermal emergency brake `0xFC`) with RX buffer drain and post-brownout `mode 0` recovery, strict `±74°` arm guard, `11.2 V` bus-voltage guard, driver status polling, and magnet-detect (`MD=1`) guard (tolerates weak-magnet `AGC=128` flag reliably).

### Measured Real-Hardware Results

| Experiment | Continuous Balance | Steady-State `δ` RMS | Link & Power Health | Plot |
|---|---:|---:|---|---|
| **Stage A:** Hand-lift upright balance (`20 s`) | **`19.98 s`** (100% of run) | **`0.96°`** (`[-2.49°, +2.34°]`) | `0` UART / `0` I²C err, `12.52 V`, `disabled_verified` | [`stageA_balance_20s_success.png`](hardware/results/stageA_balance_20s_success.png) |
| **Stage A:** Chopstick disturbance-rejection test | **`12.66 s`** (2 full recoveries to `-6.45°`) | Active recovery `3.3×` outside deadband | `0` UART / `0` I²C err, `12.54 V`, `disabled_verified` | [`stageA_chopstick_tap_test.png`](hardware/results/stageA_chopstick_tap_test.png) |
| **Stage B:** Autonomous swing-up (`20 s`) | **`14.03 s`** (caught at `5.98 s`) | **`0.87°`** (`0.23°` HF arm smoothness) | `0` UART err, `12.34–12.54 V`, `disabled_verified` | [`stageB_autonomous_swingup_success.png`](hardware/results/stageB_autonomous_swingup_success.png) |
| **Stage B:** 2-minute endurance (`125 s`) | **`117.72 s`** (`11,206` ticks @ `89.65 Hz`) | **`1.03°`** (`3,128°` active arm travel) | **`0` UART / `0` I²C err**, `12.40–12.56 V`, `disabled_verified` | [`stageB_2min_endurance_success.png`](hardware/results/stageB_2min_endurance_success.png) |

![2-Minute Autonomous Swing-Up and Continuous Balance](hardware/results/stageB_2min_endurance_success.png)

---

## Quick Start & Reproducibility

### 1. Environment Setup (Python 3.10–3.12)
```bash
git clone https://github.com/wushuaixue-boop/rz42-furuta-pendulum.git
cd rz42-furuta-pendulum
python -m venv .venv
# Linux / macOS: source .venv/bin/activate
# Windows PowerShell: .\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

### 2. Reproduce Kane Dynamics, Identification & Synchronized Simulation GIFs
```bash
jupyter notebook identification          # run 01 -> 02 -> 03 in order
python identification/render_ode_demo.py # regenerates results/kane_ode_sim.gif (unified hardware params)
python mujoco/render_mujoco_demo.py      # regenerates results/demo_swingup.gif (unified hardware params)
```

### 3. Run Interactive MuJoCo Viewer & Sysid Benchmark Suite
```bash
python -m control.viewer                 # live 3D viewer: swing-up -> LQR -> tap -> hard push -> recovery
python -m control.run_demo               # headless run, logs & plots in results/
python -m control.validate               # automated robustness tests
```

### 4. Reproduce the Real-Hardware Controller & Run on a Linux SBC
```bash
python hardware/design_controller.py     # recomputes 6-state K, 22 Hz notch & 12-state stability check
```
To run on your own PD42S1 + AS5600 Linux SBC rig (standalone, `Ctrl+C` safely disables the motor), see [`hardware/README.md`](hardware/README.md):
```bash
python3 hardware/fast_furuta.py \
  --mode swingup --no-watchdog \
  --uart-dev /dev/ttyS5 --i2c-bus /dev/i2c-3 \
  --config hardware/upright_config.json \
  --output runs/swingup_demo \
  --duration 125 --rate 100 --rpm 900 --acc 200 --gap-ms 2.5 \
  --q1-limit-deg 74 --cmd-limit-deg 65 --q2-down-raw 1821.5 --q2-sign -1
```

---

## Hardware Bill of Materials

| Part | Notes |
|---|---|
| Motor & driver | 42 mm closed-loop stepper with UART position-mode driver (PD42S1 / ZDT-42), D-shaft into arm hub (M3 set screw + heat insert) |
| Pendulum bearing | 608ZZ in a separate 3D-printed bearing housing mounted to the arm |
| Pendulum encoder | AS5600 12-bit magnetic encoder (I²C `0x36`), diametric magnet (`D6×2` / `D6×2.5`) in the pendulum journal |
| Controller board | Any Linux SBC with TTL UART (`115200 8N1`) + I²C (tested on Allwinner H618 running Debian 13) |
| Power | External `12–32 V` (`≥ 3 A`) supply with accessible physical cutoff switch |
| Structure | 3D-printed PLA (`15%` infill, 2 perimeters, M3×5×4 heat-set inserts); STEP files in [`cad/step/`](cad/step) |

## License

MIT, see [`LICENSE`](LICENSE). Builds on Henrique Ferrolho's MIT-licensed [rotary-inverted-pendulum](https://github.com/ferrolho/rotary-inverted-pendulum); see [`NOTICE.md`](NOTICE.md).
