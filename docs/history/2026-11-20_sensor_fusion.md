# Sensor Fusion: Report

> **Combined report for the fusion filter** (GPS + camera + encoder/gyro + map), car A and car B. Split from the [camera lane correction report](2026-11-10_camera_lane_correction.md) on 2026-11-30; everything before that was moved unchanged. New fusion work goes here, new camera-steering (C3) work goes there.
>
> **Section numbers:** §48–§73 keep the numbers they had in the camera report, because code comments and setup docs cite them. Any other § number cited here is in the camera report. New sections here are **§F1, §F2, …**; the camera report continues with §75.

**Goal:** one estimate of where the car is in its lane, from all sensors, each weighted by its uncertainty, with readings that don't fit rejected. The GPS stays an integral sensor; no single sensor decides alone.

**Status (2026-11-30):**
- **Switched on for tests since 2026-11-30** (`cs_estimator = 'fusion'`; C3 is frozen in [baselines/2026-11-30_c3/](../../baselines/2026-11-30_c3/BASELINE.md)). `'c3'` in [qcar/vehicle_control.py](../../qcar/vehicle_control.py) switches it off. The filter is `LaneFusion` in [qcar/lane_fusion.py](../../qcar/lane_fusion.py): extended Kalman filter on `[s, d, psi, b_al, b_lat]` (§48), axle dead reckoning (§54), camera along-route measurements (§61), speed and stop from its own uncertainty (§72).
- **On the car: 3 full laps in 5 logged drives.** F (§63) and H (§73) stopped in the roundabout on `offset -12.0 cm`; fusionDrive1–3 (§F2, 2026-11-30) completed the lap **but the wheels crossed the divider a bit on 16 → 18** (user; camera +7 … +11 cm), where C3 stays 2–4 cm right of centre. C3 remains the better driver there.
- **Offline (§F1):** drives I and J pass `replay_check.py`. All 136 false GPS readings rejected, all 275 good ones accepted; GPS cuts the error on the blind 12 → 0 straight from about 8.5 cm to 2 cm.
- **A replay pass is not enough to drive:** replays use the logged steering, so they check the estimate and not the closed loop. Drive F passes the replay and failed on the car.

**Where to pick up:**
**Next (user, 2026-11-30): use the left camera** to measure the lane where the front camera is blind (roundabout, §F4–§F5), starting with its calibration.

0. **First (§F2): the estimate from the second half of the roundabout to node 18.** The car was closer to the island at the end of the roundabout (user) while the filter said about centred. §F3 ruled out the bias state, the partial along-route correction and the process noise; the cause is not found. **§F4 (left-camera frames):** the car went inward in the roundabout because the filter's estimate was too far outward at s 8.5–9.0 (confirmed by the user); why is not established. **§F5: no heading or offset setting fixes it; the missing piece is a measurement in the blind part. Next (proposed): the left camera (plan step 3b), starting with its calibration; add a largest-error limit to `replay_check.py`; GPS room fix in parallel.**
1. **Roundabout, offline.** (a) Along-route correction before it: the filter measured +15/+16 cm in F and H where C3 applied +20 … +25 in its drives (§73); C3 applied +18.0 and +14.3 in I and J (§75), so check whether the gap persists (§F2: the measurement is no longer low, +14 … +20, but only 60–80 % of it is applied). (b) Heading: 6–10° more inward than the camera's in F and H.
2. **Closed-loop simulation** in which the filter's estimate drives the steering and which reproduces F and H.
3. **Gate before the car (proposed, not yet agreed):** that simulation clears the roundabout and `replay_check.py` passes every drive; first drives at 0.2 m/s.
4. **Then** the controlled comparison (GPS only / camera C3 / fusion, [supervisor_feedback_2026-11-05.md](../plans/supervisor_feedback_2026-11-05.md)).

**Open question for the user (from §73–§74):** in H, did the car touch the island or the edge just before it stopped? (§F4: both went outward; H clearly and far out of the lane, F only slightly, possibly still in it.)

**Fusion facts in shared sections that stay in the camera report:**

| Section | What matters here |
|---|---|
| §53–§54 | Dead reckoning carried the rear axle's offset as the front's; axle model (`axle_step`), used by both estimators |
| §55 | Ruler check in the roundabout (front −11 / rear −3 cm): ground truth for the replays |
| §56–§60 | Camera along-route correction; no uniform encoder scale error |
| §64 | Camera heading sd raised to 6° (YE 4°); the camera reads arcs ~16 % tight |
| §66 | Priorities (measurements → estimator → controller); `drive_report.py`, `replay_check.py` and its first baseline |
| §67 | Camera not moved; arcs read tight only while driving (parked steering test still open) |
| §70 | Blind 12 → 0 straight (car B): why the GPS is needed sideways |
| §74 | Filter switched off, back to C3 |
| §75 | Drives I and J, GPS survey on 4 → 14, room hypothesis |

## Earlier status bullets (moved from the camera report, as written then)

- **Fusion filter, first offline tests (§48–§49, 2026-11-20; later §52, §54, §61–§64):** written and replayed on the §46 and §40 drives; not on the car. Encoder + gyro bridge 0 → 2 to ~1 cm when the along-route position at the curve entry and the parked camera heading are right; the GPS inside the curve (+7 … +8 cm along-route error near node 2 in both drives) currently makes it worse.
- **§61 (2026-11-20, offline): fusion filter with the axle model (encoder = front axle), camera along-route measurements and GPS bias states halves the re-acquisition error on 8 drives (8.3 → 4.0 cm) and rejects no real camera fit** (the old-model filter rejected up to 26); reproduces the ruler (−12.9 / −3.6 vs −11 / −3) and the outward roundabouts. D's S-bend still under-estimated (+7 vs +19). Put on the car (§62).
- **On the car, not yet driven (§62, 2026-11-20): `cs_estimator = 'fusion'`** (REVERT `'c3'`): the filter steers, with every GPS reading, the camera fits and the camera along-route measurements; safety stops unchanged; copy `lane_camera.py` to the car. Driven (§63).
- **Drive F (§63, 2026-11-20), first on the fusion filter: stopped mid-roundabout (offset −12 cm).** In the roundabout the camera heading went to −28° while the filter's stayed −19°; the overconfident filter (sd_d 0.4 cm) drifted inward to +3.8 cm (camera +0.8), rejected the next fit, the controller cut the steering and the car really went outward (camera −8 … −10). Camera heading sd 6° removes the rejection and helps all 9 drives slightly, but not the drift; the 8° gap is either s still ~9 cm behind or the paint tighter than the map. Done (§64).
- **§71 (2026-11-20): holistic plan agreed (the filter as the single estimator, gated by `replay_check.py`).** Step 1: the front camera can't see the 12 → 0 white line reliably (contrast 2–16 grey levels; needs the left camera). **The filter as it stands passes 11/12 drives**, including car B's S-bend (drive A) and blind straight (drive B, estimate −12 where the camera saw −12) and drive F; D's S-bend still under-estimated. Done (§72).
- **§72 (2026-11-20, not yet driven): the fusion filter is back on the cars** (`cs_estimator = 'fusion'`, revert `'c3'`), with speed lowered and the stop decided by its offset uncertainty (0.2 m/s on blind stretches, stop above 7 cm, blind backstop 3.5 m). D's S-bend: the filter's +11 vs camera +20 (GPS +13) is close enough to act on. **NEXT: laps on both cars.**
- **Drive H (§73, 2026-11-20): the filter on the car stopped mid-roundabout again** (like F): it followed the camera while the camera saw the lane, but its heading stayed 6–10° more inward than the camera's, it dead-reckoned inward after the camera lost the lane, the controller cut the steering, the car (with a brief loss of achieved steering) went outward → −12 cm stop. No filter setting fixes it in replay. Filter on the car 0/2; C3 single-frame: car A full lap, car B almost. Done (§74).

## Earlier plan text (moved from the camera report's "Where to pick up", item 3, as written then)

3. **Confidence-weighted sensor fusion: GPS + camera + encoder/gyro + map (agreed with the user on 2026-11-19, before the left camera).** The user's direction: **the GPS stays an integral part of the project** (real self-driving cars use GNSS too, and a camera alone has its limits); no single sensor should be relied on alone. Now a camera fit either replaces the offset completely (`cs['d'] = mf_d`) or is ignored, and dead reckoning carries on until a fixed `cs_dr_max` (2.3 m). Instead, a small Kalman filter on offset and heading:
   - prediction by encoder + gyro, with an uncertainty that grows with distance, faster on tight curves (an along-route error Δs gives a heading error κ·Δs, §46);
   - each camera fit pulls the estimate in proportion to its confidence (fit rms, `both`/`YE` vs edge-only, curvature change in view), replacing the jump gate, confirmation and re-lock rules with one test on the innovation;
   - the safety stop triggered by the uncertainty (e.g. > ~3 cm offset sd), not by a fixed distance: earlier on tight curves, later on straights;
   - **GPS as a full input, along and across the route**, with an honest uncertainty instead of a per-place table: it holds the position along the route (§46: ±3 cm while good, ~3 % drift without it), gives the start position, cross-checks the camera, and carries the car where the camera is blind. Readings that disagree with the estimate beyond their uncertainty are rejected (the false fixes on 4 → 14 would fail this test), and the uncertainty can be learned per drive from how the GPS agrees with the camera on straights;
   - in the same filter, the position along the route (s) as a state, corrected by the GPS and later by camera curve starts/ends.
   Test offline first on the §40 and §46 logs with `c3_replay.py`. It also prepares for two cameras with different confidence.
   - **Started offline on 2026-11-20 (§48), before drives A and B, not on the car:** [qcar/lane_fusion.py](../../qcar/lane_fusion.py) + [tools/replay/fusion_replay.py](../../tools/replay/fusion_replay.py), replayed on the §46 drive. Findings: the raw GPS error is a place-dependent bias (+6 cm node 0, −8 cm on 2 → 4) and needs bias states in the filter; with them all 68 false GPS fixes are rejected and the camera fits are kept; the 0 → 2 and roundabout errors come from the along-route position at the curve entry (≈ 1.6 cm offset per cm); an uncertainty stop would have stopped at s ≈ 8.1 in the roundabout. §40 drive replayed (§49): same along-route mechanism, the dead reckoning itself is accurate, and the GPS along-route error on the 0 → 2 arc repeats (+7 … +8 cm). Next: GPS model on arcs, then along-route position at curve entries, then tuning (§49 "Next steps").
   - **Drives A and B done and replayed (§50–§52). Before item 4: the dead-reckoning axle fix of §53 (it changes `lane_fusion.predict` too, so the GPS-on-arcs work should start from the fixed model), then item 4 (GPS model on arcs) on all five drives (§40, §46, A, B, C).** §52: raw GPS sideways bias repeats by place within ~2 cm (§46, A, B); GPS on the 0 → 2 arc makes node 2 worse in all four drives (`full` 4–7 cm out); parked camera heading −1.15° / −2.06° in A / B (C3 discards it); in the roundabout the filter's uncertainty reaches 26–30 cm (nothing measures the car there). Logs `logs/car A/20261120_driveA/` (raw frames `20261120_190909`) and `20261120_driveB/` (`20261120_193052`). Items 1–3 below are done (§50–§52):
     1. evaluate each drive as planned in steps 1 and 2 above (trim, steering, node 2), from its own folder;
     2. replay each drive: `python tools/replay/c3_replay.py <folder>/raw_frames/<drive> <folder>/odometry_drive.csv <folder>/vehicle_control.log <folder>/lane_camera.csv`, then `python tools/replay/fusion_replay.py <folder>/odometry_drive.csv <folder>/vehicle_control.log <folder>/lane_camera.csv <c3_replay csv>` and `python tools/replay/fusion_drive_checks.py <folder> <c3_replay csv>`;
     3. compare with §49's tables (GPS minus camera along/across, node 2 re-acquisition, sensitivity, parked heading). Drive A/B are the first logs with the new trim (−0.04) and at 0.4 m/s on 0 → 2, and the first with raw GPS (no table) on the lower map besides §46;
     4. then continue §49 "Next steps" (GPS model on arcs first) on all four drives.
   - **Related GPS work:** the false fix on 4 → 14 (x ≈ 3.2 instead of 2.28 in every drive since 2026-11-11, §6, §46) was deferred (§13). With the GPS as an integral sensor it should be looked at: `check_pose.py` survey of 4 → 14, the room near x ≈ 3.2, y ≈ 2, and whether a landmark or recalibration removes it.

---

# Sections

## 48. Fusion filter, first offline test on the §46 drive (2026-11-20, PC only, not on the car)

**Done before drives A and B (user's choice, 2026-11-19):** the filter is replayed on logs only; `vehicle_control.py` is unchanged, so drives A and B still test one change each.

**Code:** [qcar/lane_fusion.py](../../qcar/lane_fusion.py) (filter, pure numpy, importable by `vehicle_control.py` later), [tools/replay/fusion_replay.py](../../tools/replay/fusion_replay.py) (replay, held-out test, plot). Run: `python tools/replay/fusion_replay.py "logs/car A/Fresh_Log/odometry_drive.csv" "logs/car A/Fresh_Log/vehicle_control.log" "logs/car A/Fresh_Log/lane_camera.csv"` → `Fresh_Log/fusion_replay.csv/.png`. All numbers in `lane_fusion.DEFAULTS` are first guesses, not tuned.

**Filter:** extended Kalman filter, state `[s, d, psi, b_al, b_lat]`: front-axle position along the route, offset, body heading in map coordinates, GPS error along / across the route. The heading to the lane is `psi − th(s)`, so an along-route error turns into a heading error κ·Δs on arcs (§46) inside the filter's own uncertainty. Prediction: encoder × 0.98 + gyro. Updates: camera offset (and heading where the C3 rules allow it), with sd from the fit source and rms; GPS x, y, heading. One chi-square test on each reading's innovation replaces the jump gate, confirmation and re-lock rules. `cs_max_head_fit` (§40) stays: it rejects implausible fits, not readings that disagree with the estimate. Baseline: `c3_replay.py` on the same drive gives 196 fits / 75 GPS corrections (the car: 197 / 76), so it reproduces the car's C3 estimator.

**1. The raw GPS error is a place-dependent bias, not noise.** Raw GPS position minus the camera-based estimate, at the GPS point: **+4 … +6 cm** at the start and node 0, **−7 … −9 cm** on 2 → 4, steady over ≥ 1 m (the error the old table held: its 2 → 4 row was −6.4 cm, §43). Along the route, too: up to −7 cm at s 3.6–4.1. With each reading treated as independent (±4 cm, mode `white`), 5 readings/s gave false certainty: the filter followed the GPS to −12 cm and **rejected 150 of 199 good camera fits**. Hence the bias states: Gauss-Markov in distance, sd 6 cm, correlation length 1 m, reading noise 1.5 cm (mode `full`).

**Process noise (fixed during this step):** the first version added the along-route and gyro-scale noise as `(q·ds)²` per 20 ms step, which sums to almost nothing, so the along-route sd stayed flat (5 cm) without GPS. Now `q_s² · |ds|` (0.05 m/√m) and `q_psi_scale² · |dψ|`. The numbers below are after the fix.

**2. Full replay (`full` = GPS with bias states):**

| | full | white | along | none |
|---|---|---|---|---|
| Camera fits used / rejected | 199 / 0 | 181 / 18 | 203 / 1 | 199 / 0 |
| GPS used / rejected | 66 / 68 | 65 / 69 | 93 / 41 | – |
| Offset sd > 3 cm (s mod L) | 1.26–2.05 (max 4.4), 8.10–9.20 (max 19.6), 9.52–9.94 | – | 1.71–2.06, 8.52–10.28 | 0.96–2.09 (max 12.4), 8.10–9.19 (max 21.6), 9.52–9.95 |
| Along-route sd at the roundabout entry | 9.0 cm | | 2.4 cm | 10.1 cm |

- **All 68 GPS readings from the 4 → 14 false solution to the stop (x ≈ 3.2 and the rest) were rejected by the innovation test,** and the one good reading at the stop (0.89, 3.82) was accepted.
- `along` (along-route part only, no sideways check) accepts some of the false readings once the along-route sd is honest (93 used, max |d| 60 cm): C3 needs its `cs_gps_lat_gate` for this reason. `full` checks the whole reading and doesn't.
- **The offset uncertainty goes above 3 cm in exactly the two places the car had trouble: the 0 → 2 curve and the roundabout.** In the roundabout it reaches ~20 cm: without GPS since 4 → 14 the along-route sd is ~9 cm at the entry, and κ·Δs (1.48 /m × 9 cm ≈ 8°) makes the offset unknown within a metre. **An uncertainty stop would have stopped the car at s ≈ 8.1, about 0.5 m into the roundabout**, instead of the fixed `cs_dr_max` stop at 10.0. Where the car physically left the lane in the roundabout is unknown, so it can't be said whether this was early enough. With a 3 cm stop, every drive as now would also stop in 0 → 2.

**3. Held-out test:** camera fits hidden over 1 m windows (every 0.25 m), prediction just before the next fit vs that fit:

| GPS mode | 2.3–4.4 (node 2 → 4, GPS good), 5 windows | 4.4–7.4 (4 → 14, no GPS), 8 windows |
|---|---|---|
| full | rms 3.4 cm, max 4.9; error/sd 1.3 | rms 1.0, max 2.1; error/sd 0.74 |
| along | rms 4.0, max 6.9; 1.6 | rms 0.7, max 1.3; 0.78 |
| none | rms 2.9, max 4.5; 0.74 | rms 0.6, max 1.1; 0.47 |
| white | rms 7.1, max 8.1; 4.8 | rms 0.9; 0.69 |

- On the 4 → 14 straight, 1 m blind is harmless (≤ 2 cm) and the filter's sd is about right or conservative.
- On node 2 → 4 the errors are 3–4 cm. The GPS (`full`) doesn't help yet there: its bias changes from −2 to −9 cm within ~0.3 m (s 2.4–2.7), faster than the 1 m correlation length, and the sd is slightly too small (1.3).

**4. The 0 → 2 bridge: the error comes from the along-route position at the curve entry.** At node 2 (first fit after the gap) the camera reads −8.0 cm. Predictions: C3 −3.2 (its log line), fusion `full` −15.4 ± 4.3, `along` −16.3 ± 4.0, `none` −17.3 ± 12.4. Cause: at the curve entry (s ≈ 0.32, curvature 1.1 /m, expected heading −16° within one wheelbase) the fusion's s was **5–7 cm ahead** of the car's, so it subtracted 3–5° too much lane tangent, drifting 8–9 cm per metre. Sensitivity (`none`, start s shifted; before the process-noise fix, which doesn't change the prediction in this mode):

| s at curve entry vs the car's | −3.3 cm | −0.2 | +1.8 | +4.6 | +6.6 | +7.8 |
|---|---|---|---|---|---|---|
| Node 2 prediction (camera −8.0) | −4.2 | **−7.9** | −11.1 | −14.2 | −17.4 | −20.5 |

- **About 1.6 cm of offset error at node 2 per cm of along-route error at the curve entry.** The same mechanism as the roundabout (§46), here on 0 → 2.
- With the car's s, the fusion predicts −7.9 against −8.0. Part of its difference from C3 (−3.2) is the camera heading while parked (−0.9°, all 13 parked YE fits): the fusion keeps it, C3 discards it because the 0 → 2 curve is within `cs_head_window` of the start. 1° over the ~1.7 m bridge ≈ 3 cm. **One drive, one point: not yet evidence that the fusion is better.**
- The car's s at the curve entry was closer to right than the fusion's: C3's along-route GPS nudges (gain 0.2, no bias) pulled it back ~6 cm from the start position; in the fusion `full` mode the GPS along-route information partly goes into `b_al`.

**What this means:**
- The structure works: GPS bias states are needed and make the GPS usable with the camera; false GPS fixes are rejected by one test; the uncertainty grows where the car has trouble.
- **The position along the route at curve entries is the main open problem for every blind stretch** (0 → 2, roundabout). It needs an honest along-route model and, ideally, a measurement there: the GPS along-route (bias prior), and/or the camera seeing the curve start (§23–24: not usable next to intersections) or the left camera.
- Not on the car yet. Tuning must use more than this drive.

**Next steps (proposed, one at a time):**
1. Replay the §40 drive (`raw_frames/20261118_234715` with its `odometry_drive.csv`, `lane_camera.csv`, `vehicle_control.log` in `logs/car A/`): same tables, node 2 re-acquisition, to see whether the 1.6 cm/cm sensitivity and the s offset repeat.
2. Along-route position: compare `b_al` prior / GPS along-route handling (e.g. `gps_sd_bias` along vs across) by the node 2 re-acquisition error on both drives.
3. Process noise from the held-out tests on both drives (error/sd ≈ 1), then the stop rule. Base it on clearance (|d| + 2 sd against the ~3 cm per side), not a fixed sd.
4. Drives A and B logs, when they come, replayed the same way before the filter goes on the car.


## 49. Fusion filter replayed on the §40 drive; both drives compared (2026-11-20, PC only)

**Drive:** §40 (`raw_frames/20261118_234715`, logs in `logs/car A/`), 0.2 m/s, planned stop at s = 6.6. Its GPS lines were logged **with the old correction table applied** (§43), so its GPS errors on the lower map are table-corrected. Run: `python tools/replay/fusion_replay.py "logs/car A/odometry_drive.csv" "logs/car A/vehicle_control.log" "logs/car A/lane_camera.csv" "logs/car A/raw_frames/c3_replay_20261118_234715.csv"` → `logs/car A/fusion_replay_20261118_234715.csv/.png` (the 4th argument, new, is the C3 replay drawn for comparison). C3 replay rerun with the current code: 363 fits, 139 GPS corrections, as in §43. Filter settings as in §48, unchanged.

**1. Replay summary (§40):**

| | full | white | along | none |
|---|---|---|---|---|
| Camera fits used / rejected | 364 / 0 | 364 / 0 | 364 / 0 | 364 / 0 |
| GPS used / rejected | 128 / 49 | 128 / 49 | 158 / 19 | – |
| Offset sd > 3 cm (s mod L) | 1.34–2.05 (max 4.2) | – | 1.90–2.09 | 0.94–2.02 (max 12.4) |

- All 49 GPS readings of the 4 → 14 false solution were rejected in `full`, as in §46.
- `white` doesn't fail here (no camera fits rejected): with the table on, the GPS sideways error on 2 → 4 was small (below). It fails where the GPS bias is large (§46).

**2. GPS minus the camera-based estimate (at the GPS point, cm, only where the camera-based offset sd < 1.5 cm):**

| s (mod L) | §40 across (table on) | §46 across (raw) | §40 along | §46 along |
|---|---|---|---|---|
| 13.5 (start straight) | +7.8 | +6.4 | +1.1 | −3.1 |
| 0.0 (node 0) | +9.0 | +3.7 | +1.1 | −3.8 |
| 0.5 (0 → 2 entry) | +8.9 | +4.9 | +2.8 | +0.1 |
| 2.0 (node 2) | +4.5 | −4.1 | **+8.5** | **+7.3** |
| 2.5–3.0 (2 → 4) | +0.2 | −4 … −7.5 | +4.4, +1.8 | +1.0, −3.2 |
| 3.5–4.0 | −2.5, −0.4 | −7.8, −5.5 | +1.3, +3.0 | −4.0, +0.1 |
| 4.5–5.0 (4 → 14) | −2.1, 0.0 | −6.7, −7.4 | +6.2, +9.3 | +5.2, +4.0 |

- The table's 2 → 4 rows (§43: −6.4 / +6.4 cm) roughly cancel the raw −6 … −8 cm of §46; at the start and node 0 the (pre-recalibration) table didn't help: +6 … +9 cm in both drives.
- **Along the route, both drives read +7 … +8 cm too far at node 2** (the end of the 0 → 2 curve) and +4 … +9 cm on 4 → 14. These errors repeat between drives.

**3. Node 2 re-acquisition (first camera fit after the 0 → 2 gap):**

| | §40 (camera −6.3) | §46 (camera −8.0) |
|---|---|---|
| C3 estimator | −6.4 | −3.2 |
| fusion `none` (camera + encoder + gyro) | **−6.9** ± 12.4 | −17.3 ± 12.4 |
| fusion `none`, s at the curve entry = the car's | −6.9 (it already was: +0.2 cm) | **−7.9** |
| fusion `full` | −12.2 ± 4.1 | −15.4 ± 4.3 |
| fusion `full`, GPS not used on arcs (test only) | −8.3 ± 4.8 | −10.7 ± 4.9 |
| fusion `along` | −17.4 ± 3.5 | −16.3 ± 4.0 |
| s at the curve entry vs the car's, `none` / `full` | +0.2 / +0.3 cm | +5.8 / +3.7 cm |
| camera heading while parked | −0.10° | −0.89° |

Sensitivity (`none`, start s shifted): §40 from +6.1 cm (s 8.9 cm behind) to −10.0 (2.2 ahead), **1.45 cm per cm**; §46 1.6 cm per cm (§48).

**What the two drives show:**
- **Encoder + gyro carry the car through the whole 0 → 2 curve (~1.7 m) to within ~1 cm** when the position along the route at the curve entry and the starting heading are right: −6.9 vs −6.3 (§40), −7.9 vs −8.0 (§46). The dead reckoning itself isn't the weak part.
- **Why C3 was right in §40 and wrong in §46:** the parked camera heading. C3 discards it at the start (the curve is within `cs_head_window`) and starts with 0°. In §40 the camera said −0.10° (no harm); in §46 −0.89°, ~3–4 cm over the bridge. The fusion keeps it.
- **The along-route position at the curve entry decides the rest:** ~1.5 cm offset error at node 2 per cm. In §46 the fusion's s was 4–6 cm ahead (the C3 GPS nudges had the car's s closer).
- **The GPS inside the curve makes it worse, in both drives:** its along-route reading is +7 … +8 cm too far near node 2, so each update pushes s ahead on the arc, which through κ·Δs turns the heading and the offset. Without GPS on arcs the `full` prediction improves by 4–5 cm in both drives. This is a test, not a rule to adopt: the GPS stays an input. The GPS model needs to know that its along-route error on arcs is larger and repeats.
- **The filter's uncertainty isn't right yet:** `none` says ±12 cm at node 2 where the error is < 1 cm (too pessimistic: gyro / along-route noise too large for 0.2–0.4 m/s); `full` ±4 cm where the error is 4–7 cm (too confident).

**Next steps (proposed, one at a time; paused until drives A and B are done, then run on all four drives, see the top block step 3):**
1. **GPS model on arcs:** along-route GPS uncertainty that grows with curvature, or a GPS bias with a shorter correlation length on arcs; judged by the node 2 re-acquisition on both drives (target: within ~2 cm, like `none` with the right s). Keep the GPS on straights as now.
2. **Start of the 0 → 2 curve / along-route position at curve entries:** how well `full` holds s on the start straight (it was +3.7 cm in §46), with the GPS bias at the start (+6 … +9 cm across, ±3 cm along).
3. **Process noise** from both drives (node 2 and held-out error/sd ≈ 1), then the stop rule (clearance-based).
4. Then drives A and B (logs replayed the same way) and only then the filter on the car.


## 52. Fusion replays of drives A and B; all four drives compared (2026-11-20, PC only)

Top block step 3, items 2–3. Commands as listed there (raw frames `20261120_190909` / `20261120_193052`). Outputs in each drive's folder: `c3_replay_<drive>.csv/.png`, `fusion_replay_<drive>.csv/.png`. Filter settings unchanged since §48. No code changed.

**C3 replay** (current code, logged camera stream): A 191 fits, 5 waiting, 0 gate rejections, 70 GPS corrections, max 6.0 cm; B 201 fits, 2 waiting, 76 GPS corrections, max 9.1 cm, "would stop" at s = 23.22 (car 23.24). Both reproduce the drives.

**1. Replay summary:**

| | A full | A none | B full | B none |
|---|---|---|---|---|
| Camera fits used / rejected | 194 / 0 | 194 / 0 | 203 / 0 | 203 / 0 |
| GPS used / rejected | 59 / 74 | – | 68 / 78 | – |
| GPS rejected on 4 → 14 … stop (s 4.4–10) | 71 (all) | – | 76 (all) | – |
| Offset sd > 3 cm, 0 → 2 (s mod L) | 1.27–1.70 (max 3.9) | 0.94–1.65 (9.3) | 1.29–2.08 (4.2) | 0.94–2.05 (12.4) |
| Offset sd > 3 cm, roundabout | 8.06–9.70 (**max 29.6**) | 8.07–9.71 (30.6) | 8.05–9.46 (**25.6**) | 8.04–9.48 (26.7) |
| Held-out 4 → 14 (s 4.4–7.4): rms / predicted sd / ratio | 0.9 / 1.3 / 0.67 | 0.8 / 1.3 / 0.62 | 1.4 / 1.3 / 1.06 | 1.2 / 1.3 / 0.91 |
| Held-out 2 → 4 (s 2.3–4.4) | 3.5 / 2.8 / 1.36 | 5.2 / 4.6 / 0.95 | 3.4 / 2.8 / 1.30 | 3.3 / 4.6 / 0.57 |

`white` fails again (rejects 120 / 135 camera fits, like §46) and `along` diverges (max |d| 84 / 56 cm): raw GPS needs the bias states, as in §48.

**2. GPS minus the camera-based estimate (cm), the three drives with raw GPS (§40 had the table on):**

| s (mod L) | across §46 / A / B | along §40 / §46 / A / B |
|---|---|---|
| 13.5 (start straight) | +6.4 / +3.1 / +2.8 | +1.1 / −3.1 / −0.3 / −1.5 |
| 0.0 (node 0) | +3.7 / +5.1 / +4.0 | +1.1 / −3.8 / +0.3 / −1.5 |
| 0.5 (0 → 2 entry) | +4.9 / +4.0 / +4.1 | +2.8 / +0.1 / +4.6 / +2.6 |
| 2.0 (node 2) | −4.1 / −2.0 / −4.2 | **+8.5 / +7.3 / +7.0 / +3.7** |
| 2.5–3.0 (2 → 4) | −4 … −7.5 / −7.0, −7.8 / −5.3, −8.0 | +4.4, +1.8 / +1.0, −3.2 / +1.1, −6.6 / −2.2, −7.4 |
| 3.5–4.0 | −7.8, −5.5 / −7.2, −6.2 / −7.0, −5.7 | +1.3, +3.0 / −4.0, +0.1 / −4.7, −1.1 / −9.1, −3.0 |

- **The raw GPS sideways error is the same place-dependent pattern in all three raw drives**, within ~2 cm: +3 … +6 cm on the start straight and node 0, −2 … −4 at node 2, −5 … −8 on 2 → 4. That is what the filter's GPS bias states are for, and it's stable enough to be learned.
- **Along the route, the GPS reads too far at node 2 in all four drives** (+3.7 … +8.5 cm), and too short on 2 → 4 around s 3.0–3.5 in the 2026-11-20 drives (−5 … −9 cm).

**3. Node 2 re-acquisition (first camera fit after the 0 → 2 gap):**

| | §40 | §46 | A | B |
|---|---|---|---|---|
| camera | −6.3 | −8.0 | −6.2 | −8.7 |
| C3 replay (row before the fit) | −6.4 | −3.2 | +0.1 | +0.5 |
| fusion `full` | −12.2 ± 4.1 | −15.4 ± 4.3 | −10.2 ± 2.0 | −14.9 ± 4.2 |
| fusion `along` | −17.4 | −16.3 | −10.0 | −12.0 |
| fusion `none` | −6.9 ± 12.4 | −17.3 ± 12.4 | −9.3 ± 2.3 * | −6.3 ± 12.4 |
| s at the curve entry vs the car's, `none` / `full` (cm) | +0.2 / +0.3 | +5.8 / +3.7 | +1.7 / +1.3 | +2.2 / +1.3 |
| sensitivity (`none`, cm offset per cm of s) | 1.45 | 1.6 | – * | 1.36 |
| parked camera heading | −0.10° | −0.89° | **−1.15°** | **−2.06°** |

\* Drive A has a camera fit **inside the arc at s = 1.73** (E, −6.2 cm, heading −22.7°, rms 0.15) that the fusion uses (C3 on the car left it waiting for confirmation). It anchors the prediction, so drive A's sensitivity is flat (−9.3 for every start shift) and its `none` isn't a pure dead-reckoning bridge. The camera already saw −6.2 cm there, so drive A's outward drift had happened by s 1.73. The other drives' in-arc fits (s 1.22–1.42, all three) are the outer-edge fits with heading −35 … −50° that are rejected (§40).

- **The GPS inside the curve makes node 2 worse in all four drives:** `full` is 4–7 cm further out than the camera every time (and than `none` where it is a pure bridge). This confirms §49's "Next step 1" (GPS model on arcs) as the first filter change.
- **Drive B, pure bridge:** `none` −6.3 vs camera −8.7 with s at the entry +2.2 cm; at 1.36 cm/cm the camera value corresponds to s ~4 cm further ahead. The dead reckoning carries 0 → 2 to within a few cm when s at the entry is right, as in §49.
- **Parked camera heading is larger in A and B** (−1.15°, −2.06°; the car pointing 1–2° right while parked). C3 discards it at the start (curve within `cs_head_window`, §49), and the fusion keeps it. Over the 1.7 m bridge, 2° is ~6 cm, the size of the node 2 errors. It may matter more than it did in §40/§46 (−0.1°, −0.9°). Not tested separately here.
- **Roundabout:** the filter's offset uncertainty grows to **26–30 cm** in every mode (GPS correctly rejected, camera blind), i.e. it *knows* it doesn't know where the car is there. An uncertainty stop at 3 cm would stop at s ≈ 8.05 (roundabout entry). The fusion's end s (A 10.05, B 9.46) is no better than the car's (10.02, 9.50): with no measurement in the roundabout no filter can fix it. That's the left camera's job (step 3b), or a GPS that works on 4 → 14 and in the roundabout.

**Next (top block step 3, item 4): §49 "Next steps" on all four drives, GPS model on arcs first** (target: `full` at node 2 within ~2 cm of the camera in all four). Open question for later: whether to use the parked camera heading in C3 (only matters for the car's estimator, the fusion already uses it).


## 61. Fusion filter with the axle model and camera along-route measurements, offline (2026-11-20, PC only)

**Code (offline only; the car is unchanged):**
- [qcar/lane_fusion.py](../../qcar/lane_fusion.py) `camera_s(s_true, sd)`: the camera's along-route position as a measurement of s (same chi-square test as the other updates). The axle model (`dr_model='axle'`, §54) and the GPS bias states (§48) were already there.
- [tools/checks/shift_meas.py](../../tools/checks/shift_meas.py) (new): runs the car's `lane_camera.shift_fit` on every saved frame taken while moving where the curvature changes in view, with the profile at the car's logged s → `shift_meas.csv` (`s_true` = logged s + shift, `ok` = the car's `sh_ok` rule). Usable frames per drive: §40 0, §46 4, A 3, B 2, C 6, ruler 3, D 3, E 5; all at the roundabout entry (+0.14 … +0.30 m) except D's roundabout exit (+0.14, s 9.70) and E's 16 → 18 exit (+0.08, s 10.63–10.71).
- [tools/replay/fusion_replay.py](../../tools/replay/fusion_replay.py): `--dr old|axle`, `--enc front|rear|mean`, `--shift <shift_meas.csv>` (sd 0.04 m for a fit rms < 0.06, else 0.07); prints the camera re-acquisitions (after > 0.5 m without a used fit: prediction just before vs the fit) and the along-route measurements used.

**Results, GPS mode `full` (GPS x/y/heading with place-dependent bias states), 8 drives. Mean |error| at camera re-acquisitions, cm (max in brackets):**

| Drive | old model | axle, `mean` | axle `mean` + shift | **axle `front` + shift** |
|---|---|---|---|---|
| §40 | 6.0 | 2.7 | 2.7 | **1.5** |
| §46 | 3.9 (7.8) | 6.3 (12.9) | 9.9 (21.1) | 7.8 (15.4) |
| A | 12.2 (20.7) | 2.5 | 3.1 | **3.5** |
| B | 6.6 | 5.2 | 3.6 | **3.2** |
| C | 8.6, **9 good fits rejected** | 2.9 | 4.9 | **3.4** |
| D | 12.3, **rejected the real +18 … +20 cm** | 7.4 (12.1) | 5.7 (10.3) | **5.4 (9.8)** |
| E | 15.2, **26 good fits rejected** | 4.3 | 4.2 | **3.3** |
| ruler | 1.9 | 2.7 | 3.9 | **3.6** |
| **mean** | **8.3** | 4.3 | 4.8 | **4.0** |

- **Axle model + camera along-route measurements + GPS bias states, encoder as the front axle: re-acquisition error halved (8.3 → 4.0 cm average) and no camera fit rejected in any drive.** With the old model the filter locks onto a wrong estimate and rejects real fits (E: 26, C: 9, D: the real +18 … +20 cm across the divider). All 26 along-route measurements were accepted.
- **`front` beats `mean`** in the filter (4.0 vs 4.8 cm), unlike the single-replay hint of §60; `front` stays (as on the car).
- **Ruler check** (end of the log, front / rear): old model +7.7 / +10.6 cm; axle `front` + shift **−12.9 / −3.6 cm** vs the ruler −11 / −3.
- **Roundabout, physically consistent:** with axle + shift the estimate in the middle of the roundabout is −11 … −17 cm (outward) in A, B, C (old code; the car went outward, user) and −1 … −5 cm in D and E (new code; the car stayed in its lane). The old model shows the opposite sign in A, B, C.
- **D's S-bend still under-estimated:** axle `front` + shift +7.1 cm at s 10.3–10.68 against the camera's +19 at 10.68; the filter then accepts the real fit at 10.82 (+20, prediction +10), where the car's C3 estimator ignored it and stopped. The exit measurement (+0.14 m at 9.70) was used.
- **§46 is the worst** (re-acquisition at s 9.15: −10 predicted vs +11): the car was out of the lane there (§46), and that fit may be the island's lines; not resolved.
- Not yet checked: the filter's uncertainty calibration (error / predicted sd) with the new model, and the held-out test (slow with the axle model).

**Proposed next step (step 3, to agree with the user):** the filter on the car in place of the C3 estimator: `lane_fusion.LaneFusion` with `dr_model='axle'`, `enc_axle='front'`, camera fits and `camera_s` updates from `lane_camera.py`'s `sh_*`, GPS `full`; its s, d, h drive Stanley; keep the safety stops (`cs_dr_max`, `cs_max_offset`) at first; one switch to go back to the C3 estimator. CPU: prediction with numerical Jacobian ≈ 4 × 68 µs per step on the PC (200 Hz loop).


## 62. Fusion filter on the car (2026-11-20, code only, not yet driven)

Agreed with the user after §61. **[qcar/vehicle_control.py](../../qcar/vehicle_control.py): `cs_estimator = 'fusion'`** (REVERT `'c3'`, which keeps the C3 estimator with the §57 additions, unchanged and indented under `else`). Each control step (200 Hz):
- `LaneFusion` (from `lane_fusion.py`, uploaded by `start.py`) is created at the start with s0 and the first GPS heading, `dr_model = cs_dr_model` ('axle'), `enc_axle = cs_enc_axle` ('front'). Prediction by `enc_scale` × encoder distance and the bias-corrected gyro (bias from the parked second).
- **Every GPS reading** (`gpsRaw`, before the car's jump check) goes to `fus.gps(…, 'full')` (x, y, heading with the bias states); readings repeated within 0.1 s are used once (as `fusion_replay.load`). Counts: `gps_s`, `gps_rej`.
- **Camera along-route measurement** when `lane_camera.py` sends `sh_ok`: s_true = `mf_s` + `sh_m` + (s now − s at the frame time, from a 1 s history), sd 0.04 m if `sh_rms` < 0.06 else 0.07 m (`cs_fus_shift_sd`). `lane_camera.py` now also sends `sh_rms` (13th UDP field).
- **Camera fits:** the same plausibility rules as the C3 estimator (`cs_max_head_fit` rejects the whole fit; heading only where `cs_head_kchange`/`cs_head_rms`/`cs_max_head` allow), then `fus.camera(…)`; the filter's chi-square test replaces the jump gate, confirmation and re-lock rules.
- Stanley steers from the filter's s, offset and heading (h = ψ − th(s)) as before; the curvature profile is sent with the filter's s. Safety stops unchanged (`cs_dr_max` from the last accepted fit, `cs_max_offset`, camera timeout).
- `pose=` lines add `gps_rej=`, `sd_d=`, `sd_s=`; console line `CAMSTEER: camera along-route measurement …`.

**Checked offline:** both files compile; replaying D and E through the filter with the live `sh_*` fields from `lane_camera.csv` (instead of `shift_meas.csv`) gives the same result (D 5.3 vs 5.4 cm re-acquisition error, E 3.3 vs 3.3; same 3 / 5 along-route measurements). [docs/car_A_setup.md](../car_A_setup.md) updated. Not checked on the car: CPU time per step (PC: ≈ 0.3 ms for the prediction with its numerical Jacobian).

**Next drive:** copy `lane_camera.py` to the car, same start. Expect: no `rej` of real fits, along-route measurements before the roundabout (+0.15 … +0.25 m) and at its exit / 16 → 18, the S-bend passed, `sd_d` small where the camera sees the lane and growing in the blind stretches. After: `steer_check.py`, `shift_meas.py` + `fusion_replay.py --dr axle --enc front --shift …`, then repeated laps.


## 63. Drive F (2026-11-20): first drive on the fusion filter, stopped in the middle of the roundabout

Logs: `logs/car A/20261120_driveF/` (raw frames `20261120_223328`; `shift_meas.csv` computed). Code as §62 (`cs_estimator = 'fusion'`). Start s = 13.50.

**Result:** start → 0 → 2 → 4 → 14 → roundabout without problems (no camera fit rejected, offset uncertainty `sd_d` 0.3–0.7 cm, along-route `sd_s` growing 1.9 → 8.4 cm on 4 → 14 after the GPS failure, 23–55 GPS readings rejected by the filter there). One camera along-route measurement before the roundabout: **+15.4 cm** at s 7.20 (`sd_s` 8.4 → 3.7 cm). **Stopped by `offset -12.0 cm` at s = 22.64 (8.90), heading −36°, in the middle of the roundabout.**

**What happened (full-rate logs, t from s 21.8 = 8.06):**
1. **0–1.1 s, camera sees the lane:** camera offset 0 … +1.7 cm, camera heading **−21 → −28°**; the filter's heading stayed **−18 … −20°** and its offset crept **inward to +3.8 cm** (prediction ahead of every fit). The filter claimed sd_d 0.4 cm, sd_s 1.9 cm.
2. **1.2 s:** the next fit (−0.3 cm, −28°) was **rejected** (4 cm and 8° from the estimate, chi-square). On the inward estimate the controller had already cut the command 22 → 11.5°; the achieved steering fell to ~11° and the car straightened.
3. **1.2–2.0 s, camera blind:** the filter (dead reckoning) correctly saw the car going outward; the command went to the 30° limit.
4. **2.1–2.3 s:** the camera saw **−7.7 … −9.7 cm** (the real excursion); the estimate reached −12 cm → stop.

**The 8° heading gap:** over 0–1.07 s the gyro turned 26.7° and the map turned 25.4° for the 0.30 m driven (filter heading change +1.3°), but the camera's heading to the lane went 7° outward, i.e. the painted lane turned ~34° over that stretch. Either the along-route position was still ~9 cm behind (8° / 1.48 /m; the measurement said +15 cm where drives D/E measured +19/+25 and the precomputed one here +20), or the painted roundabout's first half curves more tightly than the map. Across drives the camera heading on arcs also reads ~2° more outward than the filter (left arcs −1.4 … −2.4°, E's right arc +4.2°; straight −0.7°): a small curvature-dependent camera bias on top.

**Offline experiments (replay of F reproduces the car exactly: same rejection, same drift):**

| Change (axle front + shift, GPS full) | rejections, 9 drives | re-acq error, mean | F, prediction − camera in the critical second |
|---|---|---|---|
| as on the car (camera heading sd 3°, q_s 0.05, q_d 0.005) | 1 (F) | 3.8 cm | – (fit rejected) |
| **camera heading sd 6° (YE 4°)** | **0** | **3.6 cm** (better on every drive) | 2.4 cm (still drifts to +4.2 vs +0.8) |
| q_s 0.10 | 0 | 4.8 cm (B 3.2 → 6.8) | – |
| q_d 0.02–0.04, camera offset sd ×2 | 0 | 3.8–4.0 cm | 2.0–2.3 cm |

Trusting the camera heading less removes the rejection and helps every drive slightly; no noise setting removes the inward drift in F, because the model (gyro + map at s) and the camera disagree by 8° in heading there.

**Options (to agree with the user):**
1. Camera heading sd 6° (data-supported, small).
2. For laps now, `cs_estimator = 'c3'` (drive E's full lap) while the roundabout heading gap is investigated.
3. Investigate the gap: refit the camera's lane curvature in the roundabout (D, E, F frames) to see whether the paint is tighter than the map's R 0.676 m in its first half, and check the along-route measurement (+15 live vs +20 precomputed).


## 71. A holistic estimator instead of patches; step 1 (perception) and the filter on all 12 drives (2026-11-20, PC only)

**Why (user):** each fix exposed the next weak spot (node 2 → roundabout → S-bend → 12 → 0 straight). Diagnosis: (1) sideways position from the front camera only, dead reckoning wherever it is blind, GPS used only along the route; (2) fixed thresholds encoding guesses (jump gate, two-frame confirmation, 2.3 m blind limit, camera noise), several failures were a rule firing on a wrong guess (§57/§58/§65 confirmation, §37/§58 jump gate, §63 heading sd); (3) no adaptivity (no uncertainty, no learned biases); (4) narrow perception (yellow line and dark → bright edge only). **Agreed plan:** make the fusion filter the single estimator: (1) generic lane detection, (2) filter with honest uncertainty, numbers estimated from data, camera curve bias, GPS everywhere, speed lowered when uncertain, (3) pass `replay_check.py` on all drives of both cars, (4) laps on both cars. Drive G's setup (`'c3'`) stays on the cars meanwhile.

**Step 1 result: the front camera can't see the white line of the 12 → 0 straight reliably.** A ridge detector (narrow bright line with dark road on both sides) finds it on car A from s ≈ 12.55 (rms 0.1–0.2 cm), at **+11 … +14.7 cm from the lane centre, i.e. the lane's left boundary** where the yellow line is elsewhere (+12.85). But its contrast is tiny: 7–16 grey levels above the road in the near rows on car A, **2–4 on car B** (line near the image edge, dimmer image): fragile on car A, invisible on car B. Generic perception of that line needs the left camera (step 3b), which sees it clearly. Not pursued further in the front camera.

**The GPS sees the drift there:** sideways GPS (front axle) on the 12 → 0 straight: car A G −3.6 … +1.4 cm (camera at the end −0.8), car A E +3.8 … +4.8 (+2.3), **car B drive B −3.7 → −7.0 (camera at the end −12)**. The C3 estimator uses the GPS only along the route; the filter uses it sideways with its bias states.

**`replay_check.py` extended** to 12 drives (car A drive G, car B drive B added; truth check for car B's straight) and refined: rejected fits beyond the lane edge (|offset| > 12.85 cm, e.g. +23 cm in the roundabout = island lines) are counted separately as correctly rejected; the camera along-route measurements now include the live `sh_*` fields the car received (frames are only 5/s and missed e.g. drive G's +24.8 cm). `lane_fusion.LANE_HALF` added.

**Baseline, filter as it stands (axle, encoder front, camera heading sd 6°, GPS full): PASS 11 / 12**, no real camera fit rejected, re-acquisition error 3.2 cm mean:
- **car B drive A (S-bend failure on the car, §65): PASS, 1.9 cm**: with the live along-route measurement (+24 cm) the car's two-frame rule had dropped;
- **car B drive B (blind 12 → 0 straight, §70): PASS, estimate −8 → −12 cm** before the camera saw −12 (the car's C3 estimate said ~−0.4);
- **drive F: PASS** (no rejection in the roundabout); drive G PASS;
- CHECK: §46 (7.8 cm, the suspect fit while the car was out of its lane); and **drive D's S-bend is still under-estimated (+7.9 vs the camera's +19)**, although its re-acquisition average passes.

**So the filter as it stands would have handled every recent failure except D's S-bend fully.** Proposal (to agree): skip a separate perception step for now (the 12 → 0 line needs the left camera), do the remaining filter work of step 2 that the check shows is needed (D's S-bend; speed lowered when the offset uncertainty grows), and then put the filter back on the cars (`cs_estimator = 'fusion'`), gated by `replay_check.py`.


## 72. Filter finished for now and back on the cars: speed and stop from its uncertainty (2026-11-20, code only, not yet driven)

**Drive D's S-bend (§71's open point) needs no structural change:** the filter's estimate rises −5.7 → **+11.2 cm** by s 10.73 and the GPS independently says +13; the camera then saw +20, so the filter was ~9 cm short with a claimed sd of 3.3 cm (2.7σ). Direction and size are close enough to act on: on the car the controller would have seen the drift and steered right much earlier (the C3 estimator said +1 cm).

**Offset uncertainty on the recorded drives** (filter replays): ~0.5 cm where the camera sees the lane; 3.5–3.8 cm on the blind part of 0 → 2; 3.6–5.0 cm in the roundabout's second half and the S-bend (8.2 cm in drive C, where the old code really went wide); ~2.2 cm on 12 → 0 (GPS).

**[qcar/vehicle_control.py](../../qcar/vehicle_control.py), fusion mode only:**
- **Speed from uncertainty:** `vTarget` = min(curvature limit, `v_ref` − f·(`v_ref` − `cs_fus_v_min`)), f rising linearly from 0 at sd_d = 1.5 cm to 1 at 4 cm (`cs_fus_v_sd`), `cs_fus_v_min` 0.2 m/s: about 0.2 m/s on the blind stretches.
- **Stop from uncertainty:** `offset uncertainty` stop when sd_d > `cs_fus_sd_stop` = 7 cm (above every recorded drive where the car stayed in its lane).
- **Blind-distance backstop** `cs_fus_dr_max` = 3.5 m instead of 2.3 m (the S-bend is blind ~2.1 m). The offset stop (12 cm) and camera timeout are unchanged.
- **`cs_estimator = 'fusion'`** (REVERT `'c3'`, drive G's setup). [car_A_setup.md](../car_A_setup.md) and [car_B_setup.md](../car_B_setup.md) updated.

Not testable offline: the speed and stop rules act in closed loop. `replay_check.py` (11/12) covers the estimate. **Next: laps on both cars**, `drive_report.py` on each, compared with drive G's setup.


## 73. Drive H (2026-11-20): the filter on the car stops in the roundabout again

Logs: `logs/car A/20261120_driveH/` (raw frames `20261120_234802`). Code as §72 (`cs_estimator = 'fusion'`, speed and stop from the uncertainty). Added to `replay_check.py` (`A_H`; new `--set shift_sd=…`; truth line for F/H: prediction − camera at s 8.0–8.3).

**Result: 9.0 m, stopped mid-roundabout by `offset -12.0 cm` at s 8.80, heading −36.9°**, like drive F (§63). Before it: 0 → 2 → 4 → 14 clean (re-acquisitions 1.1 cm), one camera along-route measurement **+16.1 cm** (F: +15.4; the C3 drives measured +19.9 … +25.4 at the same place and applied them in full).

**Sequence (full-rate logs):** while the camera saw the lane (to s 8.26) the filter followed its offset (prediction − camera +0.5 … +1.3 cm), but its heading stayed at −14 … −17° where the camera read −20 → −27°. After the camera lost the lane (8.26) the filter dead-reckoned inward (+3.8 → +4.5 cm); the controller cut the command 21 → 6–8°; then **while the command rose 12 → 30° (t 3.8–4.4 s) the achieved steering fell to 5.5–7° and recovered only ~0.5 s later** (at the roundabout entry the same rise took ~0.15 s): either lost grip or contact with something. The car turned too little, the filter (correctly, from the gyro) saw it heading outward, −12 cm → stop. The uncertainty rules didn't act (sd_d 0.5–2.2 cm, `v_target` 0.30).

**Offline:** car-faithful replays (live along-route measurements only) reproduce the inward drift after the camera loss for every camera-heading sd (3/4/6°) and along-route sd (0.04/0.10/0.20 m): no setting fixes it. Drive F's "camera −9.7 cm at s 8.43" (§63) was three `hbad` fits with headings −3.6 … −9° where −22° is expected, and 14 cm within 0.17 m is not possible, so those fits were probably wrong, not the truth.

**Record:** filter on the car 0 / 2 (F, H, both in the roundabout); C3 with single-frame corrections: car A full lap (G), car B to the last straight (§70). **The clearest difference is the along-route correction before the roundabout:** C3 applies the full camera value (+20 … +25 cm); the filter measured +15/+16 and applied ~14 of it, so in the roundabout its s and, through κ·Δs, its heading were off by several cm and degrees.

**Proposal (to agree):** back to `cs_estimator = 'c3'` for laps now (G's setup); then investigate the filter's roundabout behaviour offline (the along-route measurement's size and weight before the roundabout, the heading in the roundabout), and ask what the car did physically before the stop in F and H.

## F1. Drives I and J replayed through the filter (2026-11-30, PC only)

Drives I and J (`logs/car A/20261130_driveI/`, `20261130_driveJ/`, camera report §75) were steered by C3, after a recalibration of car A. Replayed through `fusion_replay.run` (axle, encoder front, default settings) and `replay_check.py`. No code changed; the replays wrote `shift_meas.csv` into both folders.

| | Drive I | Drive J |
|---|---|---|
| `replay_check.py`: camera fits used / rejected (+ impossible) | 314 / 0 (+0) | 311 / 0 (+2) |
| Re-acquisition error, mean / max | 2.1 / 3.1 cm | 2.7 / 5.4 cm |
| Verdict | PASS | PASS |
| False GPS readings accepted, GPS mode `full` | 0 / 68 | 0 / 68 |
| Good GPS readings accepted, `full` | 136 / 136 | 139 / 139 |
| False GPS readings accepted, mode `along` | 25 / 68 | 24 / 68 |
| Re-acquisition after 12 → 0 (s 13.2), `full` | −1.5 cm | −2.0 cm |
| Same, mode `none` | −8.3 cm | −8.7 cm |

(False = more than 0.3 m from the C3 estimate.)

- **The filter rejects the false GPS on 4 → 14 and in the roundabout completely, with no good reading lost.** The car's own EKF jump check rejected 56 good readings in drive I after its pose had drifted.
- **GPS along the route only is not enough:** mode `along` accepts about a third of the false readings and rejects 5 camera fits in each drive. The full position and heading are needed.
- **GPS is worth about 6–7 cm on the blind 12 → 0 straight.**
- Same `replay_check.py` run: E, G and F PASS; **H CHECK** (re-acquisition 5.6 cm mean, 10.6 max). PASS 5 / 6. F and H failed on the car.
- **Limits:** the reference is the C3 estimate, which the GPS also nudges along the route; the steering isn't simulated, so the roundabout failures are not tested by this. No along-route measurement was rejected in these replays, so whether the filter catches a wrong one is unproven.

## F2. Three consecutive drives on the filter: full laps, but over the divider on 16 → 18 (2026-11-30)

Logs: `logs/car A/20261130_fusionDrive1/`, `_fusionDrive2/`, `_fusionDrive3/` (raw frames `20261130_221017`, `_222240`, `_222726`). Code as the frozen C3 copy except `cs_estimator = 'fusion'`. Same start, consecutive, hand stops after the lap. An earlier lap on the filter that day wasn't logged and isn't counted.

**Result: 3 full laps in 3, no safety stop, no camera fit rejected, GPS readings rejected 73 / 72 / 71.** User: near node 18, entering from 16, the wheels crossed the divider a bit, then the car moved back into its lane and went on; at the end of the roundabout the car was closer to the island, not outward and not centred.

| | 1 | 2 | 3 | C3 I / J |
|---|---|---|---|---|
| Distance | 14.78 m | 14.49 m | 14.90 m | 14.50 / 14.74 m |
| Mean offset on 2 → 4, 4 → 14 | +0.4, +0.4 cm | +0.4, +0.3 | +0.4, +0.4 | +0.5 … +1.3 |
| Roundabout rows at the steering limit | 5 % | 20 % | 22 % | 0 % |
| Camera fits inside the 16 → 18 arc | 0 | 0 | 0 | 30 / 28 |
| First camera fit after the blind ~2 m (s ≈ 10.6) | +6.9 cm | +9.1 | +10.7 | −7.3 / −10.5 (s ≈ 9.9–10, first single fits; then −2 … −4) |
| Filter's prediction there (claimed sd ~3.4) | +1.2 | +1.0 | +1.2 | |
| Along-route measurement before the roundabout / applied | +14.8 / +9 cm | +20.0 / +12 | +13.9 / +11 | +18.0 / +14.3, in full |
| Along-route measurement at the exit (s ≈ 9.9) | none | none | none | +10.0 / +10.1 |
| Camera heading minus estimate, s 8.0–8.3 | −4° | −4° | −4° | −1 / −1° |
| Largest inward estimate, s 8.0–8.3 | +0.6 cm | +0.5 | +1.0 | +1.9 / +1.9 |

- **The car was over the divider on 16 → 18** by the camera (+6.9 … +10.7 cm; half width 9.75 of the 12.85 cm half lane, so 3.1 cm to spare) and by the user. The next fits fall back steadily.
- **The filter was overconfident there:** about +1 cm with a claimed sd of 3.4, camera +7 … +11 (error 5.7–9.5 cm).
- **GPS is not the cause.** The estimate jumps 3–4 cm right in drives 1 and 3 when the GPS comes back, but replays without GPS there predict −2.3 … −7.1 cm where the camera saw +7 … +11. GPS put the car 3–7 cm further along the route than the filter at s ≈ 10 and the filter didn't follow fully; whether the GPS bias state absorbs it is untested.
- **Where it starts (hypothesis):** in the blind second half of the roundabout. In drives 2 and 3 the filter said 3.5–3.9 cm **outward** at s ≈ 9.0 and the command was at the left limit for 28–34 % of s 8.7–9.9, while the user saw the car closer to the **island** at its end. A wrong outward estimate makes the controller steer further inward.
- **Independent check, not conclusive:** encoder + gyro integrated backwards from the camera fits after node 18 (no filter, no GPS) gives the car left of the filter's estimate at s 10.1–10.5 in all three (+4 … +13 cm) and from s 9.4–9.9 in drives 2 and 3. **The direction agrees with the user; the size can't be used:** on C3 drives I, J, G the same method is 5 cm off at s 10.3 and about 8 cm at 10.1 against the camera, and 3° of heading moves it 4–8 cm.
- **F and H, open:** their stops were on the filter's own estimate (−12 cm outward). If that estimate was as wrong as here, they may have stopped while still in the lane. Not known.
- **Compared with F and H:** the inward drift at s 8.0–8.3 (+3.4 / +4.0) didn't recur (≤ +1.0); the heading gap is still there (−3° then, −4° now). Why the laps completed now is not established: the car was recalibrated in between, the filter code is the same.

**Verdict:** on the straights the filter centres slightly better than C3; on 16 → 18 it is worse. **Not ready to replace C3.**

## F3. Why the filter is wrong from the roundabout to node 18: three causes ruled out, cause not found (2026-11-30, PC only)

§F2's item 0. Replays of fusionDrive1–3, F, H, G, I, J, E, D (axle, encoder front, GPS full, live along-route measurements only). No code changed.

**Ruled out as the main cause:**

| Idea | Test | Result |
|---|---|---|
| The along-route correction is applied only in part | sd 0.04/0.07 → 0.02 and 0.005 m (nearly in full) | heading gap, offset at s 8.6–9.3 and node 18 error unchanged on fusionDrive1–3 |
| The GPS bias state holds s back | `gps_sd_bias` 0.06 → 0.03 / 0.015 / 0.005 | fusionDrive1–3 −5.7/−8.1/−9.4 cm → −7.2/−6.8/−7.4 at best; camera rejections 3 → 6 / 18 / 55, all re-acquisitions 4.5 → 4.7 / 5.2 / 5.3 cm: worse overall |
| More along-route process noise | `q_s` ×2 | gap −3 … −5 → about −2, node 18 error unchanged on fusionDrive1–3 |

**The heading gap is a property of the filter, not of these drives.** Replayed through the filter, the camera's heading minus the filter's at s 8.0–8.7 is −2.5 … −5.0° in all ten drives, including G, I, J. C3 shows about 0 **because it sets its heading to the camera's** (`cs['h'] = camRx.mf_h`), so its small gap is no proof that the camera is right; the camera is known to read arcs about 2° outward (§63–§64). Corrects §F2 and the earlier reading of §73.

**What fits the node 18 errors:** the along-route difference to the GPS at s 9.9–10.5 and the filter's error at the first camera fit (prediction − camera) are strongly related (r = −0.91, 8 drives): GPS ahead of the filter by 3–5 cm (fusionDrive1–3, D, E) → estimate 5–9 cm too far right; GPS behind by 1–6 cm (G, I, J) → 3–5 cm too far left. Geometrically, being Δs behind before the 55° right turn puts the car about 0.8·Δs left of the estimate after it. Correlation only: the same position error moves both numbers, and the GPS has its own sideways bias there. C3's G, I, J are not more accurate than the filter, they err the other way (early turn-in, right of centre, with room to spare), like drives C and D in §58.

**The exit measurement is missing because the fits are bad there:** in fusionDrive1–3 the camera tried 7–9 times per drive at s 9.4–9.9, all unusable (rms mostly 0.2–10, limit 0.15; one good-rms frame failed the gain rule); in I, J, G a single frame at s 9.75–9.79 was clean (rms 0.04–0.06) and gave +10 / +10 / +6 cm. Many of the unusable fits in the filter drives also read +0.1 … +0.2 m, but they can't be trusted. Between s 9.3 and 10.6 the camera gave 0–4 lane fits in the filter drives, 18–20 in I, J, G. Likely the car was out of position already, so the camera couldn't help; that is the consequence, not the cause.

**Not found:** where the estimate first goes wrong in the blind part s 8.7–9.4. Only the front camera was used here, and it is blind there. **Next:** the left camera. Its frames (`_left.jpg`, saved with every drive's raw frames) show the roundabout lane, and give an independent view of where the car is at s 8.5–10 in fusionDrive1–3 and I, J.

## F4. Left-camera frames: where the car really was in the roundabout (2026-11-30, PC only)

Saved `_left.jpg` frames, s 8–9.75, fusionDrive1–3, F, H and C3 drives I, J, G. [tools/checks/left_ring_check.py](../../tools/checks/left_ring_check.py) fits the island's dark inner ring; the lower its bottom edge, the closer the car. Scale: 4.1 ± 0.4 px/cm from the front camera's offset at s 8.0–8.5 (46 points, residual 2 px); a geometric guess gives 2.7 px/cm, so sizes are given as a range. **Uncalibrated camera: differences between drives are more reliable than absolute offsets;** all drives rise by 3–5 cm (at 2.7 px/cm) at s 8.5–8.9 compared with the front camera, unexplained.

**Offset from the left camera (cm, + = toward the island) and the car's own estimate:**

| | s 8.7 | s 9.0 | s 9.3 | s 9.6 |
|---|---|---|---|---|
| C3 I, J, G left camera | +3.5 … +6 | +2 … +3.5 | −1 … +2 | −3 … −2 |
| C3 I, J, G estimate | +0.7 | +0.7 | +0.8 | +0.7 |
| fusionDrive1 left camera | +2 … +3 | +4 … +6 | **+4 … +6** | +2 … +3 |
| fusionDrive1 estimate | −1.7 | −0.5 | +0.5 | +0.6 |
| fusionDrive2 left camera | +2 … +3 | +5 … +8 | **+9 … +14** | +7 … +10 |
| fusionDrive2 estimate | −3.9 | −3.0 | −0.2 | +0.5 |
| fusionDrive3 left camera | +2 … +3 | +4 … +6 | **+8 … +12** | +5 … +8 |
| fusionDrive3 estimate | −4.5 | −3.4 | −0.3 | +0.5 |

(Ranges use both scales; I's 9.38 and a few other misfits excluded, see the overlays the script writes.)

- **The user's observation is confirmed:** in all three filter drives the car was closer to the island than in I, J, G by the end of the roundabout (about 4–14 cm by drive), most in drives 2 and 3.
- **In drives 2 and 3 the filter said 4 cm outward at s 8.7–9.0 when the car wasn't:** relative to C3 at the same place the car was only 1–2 cm further out at s 8.7–8.8, the estimate 4.6–5.2 cm. The controller then steered at the left limit and the car went inward, while the estimate came back to about 0. The estimate's error grows over s 8.7–9.3 to about 9–14 cm in drives 2 and 3 (4–6 in drive 1).
- **So the S-bend crossing starts in the roundabout** with an overcorrection to a partly wrong estimate. Not established: why the estimate first goes outward at s 8.5–8.7.
- **F and H (asked in §74):** both went outward, not only in the estimate. **H was clearly and far outside the lane** (seen in the images, the ring fits fail there; the island is small in the frames and a wide strip of road lies between). **F was only slightly outward, possibly still in the lane** (3.1 cm to spare; ring bottom about the same as at d = 0, about 1–6 cm outward allowing for the offset above) when the estimate said −11 … −12: the filter overstated it.
- **Limits:** one gauge on one island; not a general lane measurement, and no calibration.

## F5. Camera heading and offset settings tested against the ring: no setting fixes it (2026-11-30, PC only)

Filter replays (axle, encoder front, GPS full, live along-route measurements) of I, J, G and fusionDrive1–3, judged against §F4's ring. Spread = how differently the estimate follows the ring from drive to drive at s 8.6–9.7 (the common part removed, so the ring's unknown offset doesn't matter). Extra error = fusionDrive2–3 against I, J, G at s 9.2. Scale 4.1 px/cm (2.7 gives larger numbers, same ranking of the options that matter). No car code changed.

| Variant | Spread, cm | Extra error, cm | Node 18 error, fusionDrive1 / 2 / 3 | I / J / G |
|---|---|---|---|---|
| default | 2.29 | −6.1 | −5.7 / −8.1 / −9.4 | +3.1 / +5.4 / +5.4 |
| camera heading sd 3° (2° YE) | 1.95 | −5.2 | −6.1 / −7.9 / −9.7 | +1.8 / +4.7 / +4.7 |
| heading sd 12° | 2.62 | −6.9 | −5.5 / −8.0 / −9.3 | +4.6 / +6.5 / +6.1 |
| heading not used | 2.79 | −7.3 | −4.9 / −7.9 / −9.2 | +5.6 / +7.2 / +6.6 |
| heading corrected by +2° on arcs | 2.30 | −6.1 | −5.0 / −7.4 / −9.0 | +4.3 / +6.7 / +6.1 |
| heading corrected by +4° | 2.26 | −6.0 | −4.5 / −6.6 / −8.4 | +5.6 / +7.9 / +6.8 |
| offset corrected by +2 cm | 2.24 | −5.9 | −5.0 / −7.4 / −8.7 | +2.9 / +4.8 / +4.8 |
| camera offset sd ×3 | 1.57 | −4.2 | −5.5 / −7.2 / −8.7 | +3.1 / +5.5 / +5.4 |
| camera offset sd ×10 | 1.64 | −4.1 | −6.1 / −7.3 / −8.6 | +2.9 / +8.4 / +6.6 |
| *diagnostic:* drop camera fits at s 8.45–9.9 | 1.85 | −4.7 | −4.9 / −7.3 / −8.4 | +4.1 / +6.3 / +5.7 |
| *diagnostic:* drop camera fits at s 8.0–9.9 | **0.78** | **−1.3** | **−2.3 / −2.1 / −3.7** | +10.8 / +12.1 / +8.9 |

- **The camera heading is not the cause.** Trusting it less makes it worse, trusting it more is slightly better, a constant correction changes almost nothing.
- **The front camera's offset fits in the roundabout are involved.** Without them the estimate follows the ring much better, and fusionDrive1–3's node 18 error falls to 2–4 cm, **but I, J, G get worse (9–12 cm)**, so leaving them out is no fix, and it is place-specific. Their first fits there (−7 … −10 cm at s 9.9–10.0) are themselves doubtful.
- **Larger offset uncertainty helps a little and costs more.** `replay_check.py` (now 18 drives with I, J and fusionDrive1–3): ×1 PASS 16/18, re-acquisition 3.3 cm; ×2 16/18, 3.5; ×3 16/18, 3.6; ×6 11/18, 5.2; ×10 11/18, 5.5.
- **`replay_check.py` is not sensitive enough here:** fusionDrive1–3 all PASS (mean 3.2–3.6 cm) although their largest re-acquisition error is 5.7 / 8.1 / 9.5 cm and the wheels crossed the line. A limit on the largest error should be added.
- **Conclusion:** no setting tested fixes the estimate in the roundabout; the missing piece is a measurement there, not a weight. Caution: the ring scale was taken from the same front-camera fits (s 8.0–8.5), so the ring is not fully independent of them in that stretch.

## Files

| File | What |
|---|---|
| [qcar/lane_fusion.py](../../qcar/lane_fusion.py), [tools/replay/fusion_replay.py](../../tools/replay/fusion_replay.py) | Fusion filter (GPS bias states) and its offline replay / held-out test (§48, §49); per-drive checks (GPS vs camera, node 2 re-acquisition, sensitivity, parked heading): [tools/replay/fusion_drive_checks.py](../../tools/replay/fusion_drive_checks.py); results `logs/car A/Fresh_Log/fusion_replay.csv/.png` (§46 drive), `logs/car A/fusion_replay_20261118_234715.csv/.png` (§40 drive) |
| [tools/replay/replay_check.py](../../tools/replay/replay_check.py) | Fixed check of all recorded drives, run before every estimator change (§66) |
| [tools/checks/shift_meas.py](../../tools/checks/shift_meas.py) | Camera along-route measurements per drive (§61) |
| `logs/car A/20261120_driveF/`, `20261120_driveH/` | Drives on the filter, both stopped in the roundabout (§63, §73) |
| `logs/car A/20261130_driveI/`, `20261130_driveJ/` | C3 drives replayed in §F1 |
| [tools/checks/left_ring_check.py](../../tools/checks/left_ring_check.py) | Left-camera ring gauge for the roundabout (§F4) |
| `logs/car A/20261130_fusionDrive1/`, `_fusionDrive2/`, `_fusionDrive3/` | Filter drives, full laps, over the divider on 16 → 18 (§F2) |
