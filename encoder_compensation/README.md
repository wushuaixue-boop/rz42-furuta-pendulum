# AS5600 compensation for the clamped Furuta bench

This folder contains the software calibration for the AS5600 on the clamped
PD42S1 bench, along with the original training and validation recordings. The
motor replayed the repository’s [simulated pendulum validation swing](../dataset/experiments/swing_A0.60_f1.30_val.csv)
at its original 12-second timing. Both encoders measured the same shaft. The
PD42S1 encoder supplied the reference angle. Model inputs come from the AS5600.

## Explore the measurements

![Validation angles and residual](measured_angles.png)

Download [the interactive figure](measured_angles.html) and open it locally in
a browser. It works offline. [The plotted angle samples](measured_angles.csv)
are also available as a CSV.

The motor and compensated AS5600 traces use the motor’s angular coordinate in
degrees. Zero seconds marks the start of the swing. The requested trajectory is
the command reference. The residual is compensated AS5600 minus measured motor
phase, wrapped to ±180°. The AS5600 was logged at 500 Hz. Scoring used the 238
eligible timestamped motor positions in the independent validation run.

| Validation condition | Samples | RMS | 95th percentile absolute | Maximum absolute |
|---|---:|---:|---:|---:|
| Complete swing | 238 | 0.276° | 0.507° | 1.066° |
| Above 40 RPM (AS5600 speed estimate) | 52 | 0.229° | 0.454° | 0.756° |

The sensor reported a weak magnetic field. At the same motor count its resting
reading changed by 0.26° during training, then returned to the same median after
validation. Changing the mount, magnet, direction convention, or encoder zero
can change the mapping. Recheck it against a reference after assembly.

## Use the estimator

Run from this folder. Runtime estimation requires only Python 3 and its
standard library. [high_speed.json](high_speed.json) contains the frozen
coefficients, including the underlying direction-conditioned angular correction.
Keep one estimator for the stream so it can track motion direction and velocity.

```python
import json
from pathlib import Path
from high_speed_angle import Estimator

estimator = Estimator(json.loads(Path("high_speed.json").read_text()))

def compensated_angle(raw_count, read_start_s, read_end_s):
    # All times are seconds on the same monotonic clock.
    estimator.update(raw_count, (read_start_s + read_end_s) / 2)
    return estimator.estimate(read_end_s)
```

Pass valid, magnet-detected 12-bit readings. The output is motor phase in degrees
modulo 360. The estimator returns `None` until it has observed a direction of
travel and for stale estimates. The estimator provides a measurement and sends
no motor commands.

## Reproduce the validation

Offline scoring additionally uses NumPy and pandas. From this folder run:

```sh
python -m pip install numpy pandas
python high_speed_fit.py score data/furuta_20261208T120622_260774Z high_speed.json
```

This writes the scored samples and metrics in the validation directory.
Training used `data/furuta_20261208T120527_291975Z`. To reproduce the fit, use
`python high_speed_fit.py fit data/furuta_20261208T120527_291975Z base_10rpm.json`.
The training and validation directories contain the independent 500 Hz I²C log,
paired motor telemetry, and run metadata. The motor setpoints were updated every
50 ms. Both runs use [the same smoothed swing](data/requested_swing.csv),
expressed as an offset from the staged starting position in degrees.
