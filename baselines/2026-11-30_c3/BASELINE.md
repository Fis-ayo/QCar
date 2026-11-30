# Frozen baseline: camera steering (C3), 2026-11-30

Copy of `qcar/` for the controlled comparison (GPS only / camera C3 / fusion). **Don't edit these files.** New work goes in the project's `qcar/`.

| File | What |
|---|---|
| `qcar/*.py` | The car code, as on the PC on 2026-11-30 |
| `reference_scan/*.mat` | Car A's calibration scan of 2026-11-30 14:33 (PC copy, for the record; a new calibration replaces it on the car) |
| `config.txt` | IPs and paths on that day (car A) |
| `SHA256SUMS` | Checksums; check with `sha256sum -c SHA256SUMS` (Git Bash, in this folder) |

## Settings (`vehicle_control.py`)

| Setting | Value |
|---|---|
| `use_camera_steer` | `True` |
| `cs_estimator` | `'c3'` (filter off) |
| `cs_dr_model`, `cs_enc_axle` | `'axle'`, `'front'` |
| `cs_shift_use`, `cs_shift_gain`, `cs_shift_confirm` | `True`, 1.0, `False` (single-frame along-route correction, §68) |
| `v_ref`, `use_curve_speed` | 0.4 m/s, `True` |
| `steering_trim`, `K_stanley`, `K_soft` | −0.04, 1.5, 0.05 |
| `enc_scale`, `gps_scale` | 0.98, 1.0 |

## Drives with these settings (§ in the [camera report](../../docs/history/2026-11-10_camera_lane_correction.md))

| Drive | Result |
|---|---|
| Car A drive G (§69) | Full lap |
| Car A drive I (§75) | Full lap, after the 2026-11-30 recalibration |
| Car A drive J (§75) | Full lap, after the 2026-11-30 recalibration |
| Car B drive B (§70) | 13.8 m, stopped on the blind 12 → 0 straight |

**What "with these settings" means:** `start.py` uploads `qcar/*.py` at launch, and the PC files were last changed on 2026-11-20, so drives I and J should have run this `vehicle_control.py` and `lane_fusion.py`. The version on the car can't be checked from the logs. `lane_camera.py` is started by hand before launch, so the running copy was whatever was on the car then. Drive G and car B's drive B were before the last edits of 2026-11-20 (`vehicle_control.py` 17:56, `lane_camera.py` 18:15), so their files are not guaranteed identical to these. `lane_fusion.py` (17:41) was also saved after both.

Not included: the Quanser libraries (`hal`, `pal`) on the car, and the cars' calibrations.

## Running it

`start.py` always uploads `qcar/`, so for a baseline drive:
1. Copy the current `qcar/` to a safe place.
2. Copy this folder's `qcar/*.py` into `qcar/`.
3. Copy this `lane_camera.py` to the car by hand and start it, then `run_all_cars.bat`.
4. Put the saved `qcar/` back afterwards.
