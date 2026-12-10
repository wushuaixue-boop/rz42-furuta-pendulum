# Real-Hardware Sim-to-Real Deployment (`hardware/`)

This folder contains the real-time Linux controller, controller synthesis script, identified configuration, and measured hardware plots that bridge the simulated RZ42 model to the physical Furuta pendulum rig.

## Hardware Setup

| Subsystem | Interface | Notes |
|---|---|---|
| Closed-loop stepper | PD42S1 over TTL UART (`115200 8N1`) | Position mode (`0x62 00`), absolute position commands (`0xF2`), clean disable (`0xFA 01`), `12–32 V` (`≥ 3 A`) external supply |
| Pendulum angle sensor | AS5600 over I²C (`0x36`) | Single 3-byte combined read (`STATUS + RAW_ANGLE`, `~0.6 ms`); requires `MD=1` (works reliably even with `weak=1` magnet flag) |
| Host computer | Linux SBC (tested on Allwinner H618 / Debian 13) | Non-blocking UART + I²C loop running at `~90 Hz` (`11.0 ms` median period) |

## Files

- [`fast_furuta.py`](fast_furuta.py) — Standalone real-time controller supporting multisine identification (`--mode id`), hand-lift upright balance (`--mode balance`), and full autonomous swing-up + upright catch & balance (`--mode swingup`).
- [`upright_config.json`](upright_config.json) — Identified physical parameters, 6-state delay-augmented Δu-LQR gains `K`, `22 Hz` biquad notch coefficients, and PLL resonant swing-up settings.
- [`design_controller.py`](design_controller.py) — Reproducible synthesis script that recomputes `K` and the `22 Hz` notch from the identified plant and verifies exact 12-state closed-loop stability across parameter uncertainty.
- [`results/`](results) — Measured plots from physical system identification, 20 s upright balance, chopstick disturbance rejection, 20 s autonomous swing-up, and 2-minute (`117.7 s`) continuous upright endurance.

## Reproducing the Controller Design

```bash
python hardware/design_controller.py
```

## Running on a Linux SBC

> **Safety checklist before enabling the motor:**
> 1. Verify the arm is centered with at least `±90°` of unobstructed travel and cable slack.
> 2. Keep a physical power cutoff switch within immediate reach.
> 3. Confirm your UART device (`/dev/ttyS5`) is not used as a Linux console and that the PD42S1 stall protection is enabled.
> 4. Pressing `Ctrl+C` (or any guard trip: arm limit, bus voltage `< 11.2 V`, driver fault, magnet loss) cleanly disables the motor with `0xFA 01` and verifies `enabled=False, 0 mA, 0 RPM`.

### 1. Hand-lift upright balance (`20 s`)
The motor stays **disabled** until you hold the pendulum vertically within `±8°` for `40 ms`, then catches and balances:

```bash
python3 hardware/fast_furuta.py \
  --mode balance --no-watchdog \
  --uart-dev /dev/ttyS5 --i2c-bus /dev/i2c-3 \
  --config hardware/upright_config.json \
  --output runs/balance_test \
  --duration 20 --rate 100 --rpm 900 --acc 200 --gap-ms 2.5 \
  --q1-limit-deg 72 --cmd-limit-deg 65 --q2-down-raw 1821.5 --q2-sign -1
```

### 2. Autonomous swing-up + upright balance (`20 s` or `125 s` endurance)
Leave the pendulum hanging freely at rest with hands clear:

```bash
python3 hardware/fast_furuta.py \
  --mode swingup --no-watchdog \
  --uart-dev /dev/ttyS5 --i2c-bus /dev/i2c-3 \
  --config hardware/upright_config.json \
  --output runs/swingup_2min \
  --duration 125 --rate 100 --rpm 900 --acc 200 --gap-ms 2.5 \
  --q1-limit-deg 74 --cmd-limit-deg 65 --q2-down-raw 1821.5 --q2-sign -1
```

## Measured Hardware Evidence (`hardware/results/`)

- **Free-decay & multisine ID:** [`step1_free_decay.png`](results/step1_free_decay.png) (`RMSE = 0.315°`), [`step2_fast_id.png`](results/step2_fast_id.png) (`R² = 0.917`)
- **Stage A upright balance (`19.98 s`, `0.96°` RMS):** [`stageA_balance_20s_success.png`](results/stageA_balance_20s_success.png)
- **Disturbance rejection (two chopstick hits up to `-6.45°`):** [`stageA_chopstick_tap_test.png`](results/stageA_chopstick_tap_test.png)
- **Stage B autonomous swing-up (`14.03 s` balance, `0.87°` RMS):** [`stageB_autonomous_swingup_success.png`](results/stageB_autonomous_swingup_success.png)
- **Stage B 2-minute endurance (`117.72 s` continuous balance, `1.03°` RMS, `0` UART / `0` I²C errors):** [`stageB_2min_endurance_success.png`](results/stageB_2min_endurance_success.png)
