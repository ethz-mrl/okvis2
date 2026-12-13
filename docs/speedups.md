# Making OKVIS2 faster without changing its output

OKVIS2 got slower the longer a clip ran. On our 25-minute production clip it took 2 h 47 min. After the changes below it takes 1 h 18 min. On our test clips in deterministic mode, the trajectories are byte-identical to the original code, except for one bug fix noted below.

All numbers are from one arm64 machine. Except in the Monado section, the baseline is upstream `a2ea006` with the five production patches.

## Why it was slow

Every frame runs a loop-closure search against every keyframe seen so far. Every marginalisation removes blocks from a Ceres problem that keeps growing. Both costs grow with clip length, so total runtime grew faster than linearly. Most of the gains came from these two places.

## What changed

Except where noted, each change was checked against reference trajectories in deterministic mode (`estimator_parameters.deterministic`) and gave byte-identical realtime and final CSVs.

| Change | What it does |
|---|---|
| Deterministic mode | Fixed RANSAC seeds, single-threaded Ceres, a synchronous full-graph solve, and a Ceres patch that makes the parameter-block layout independent of heap addresses. With these, a change can be checked by comparing output files byte for byte. Off by default. |
| Faster DBoW2 queries | Flat-array L1 scoring, vectors for the inverted-file rows, and one bag-of-words transform per frame instead of two. The loop-closure query timer drops 97%. |
| Faster DBoW non-max suppression | Rewritten on flat arrays. It deliberately reproduces the original's quirks; a unit test compares it with the old version. |
| NEON Hamming distance | A 48-byte BRISK descriptor distance with the same tie-breaking. Loop-closure descriptor matching drops 55%, together with the next change. |
| Loop-closure verification | Caches old-frame data, verifies candidates in parallel and acts on the results in rank order. Old candidates (over 120 s) that recently failed verification are retried less often; this is a heuristic, and a skipped candidate could in principle have verified. |
| Ceres fast removal | Enables `enable_fast_removal` in `ViGraphEstimator::clear()`, with a patched Ceres that removes dependent blocks in a fixed order. |
| Pose-only subproblem | Pose-only realtime solves run on a small Ceres problem of just the free blocks, instead of the full problem. |
| Smaller costs | No per-frame landmark copies in `matchToMap` or publishing; a thread-safe `okvis::timing`. |
| Overlap fix (video-pipeline PR #2518) | **Changes output.** Overlap was computed from frame images, which are freed for older frames, so pose-graph frames scored zero and loop-closure frames were never expanded. It now uses the camera geometry. The trajectory change is within run-to-run noise. |

Tried and dropped: a flat `BlockSparseMatrix` in Ceres (identical output, no measurable gain).

## Production clip (25 min, 30 fps, production config)

| Build | Wall time | Speedup |
|---|---|---|
| Baseline | 2:47:11 | 1.00× |
| + DBoW, Hamming, small costs, Ceres fast removal | 1:47:41 | 1.55× |
| + verification changes, pose-only subproblem | 1:25:42 | 1.95× |
| + overlap fix | 1:18:18 | 2.14× |

## Monado SLAM dataset (accuracy and speed)

The dataset is Valve Index stereo fisheye at 54 fps with 1000 Hz IMU and Lighthouse ground truth. The baseline here is upstream `a2ea006` with no patches; ours is all the changes above. Both builds use the same headless runner and the same config: EuRoC IMU noise, loop closures on, no final BA. ATE is RMSE after SE(3) alignment, without scale.

| Sequence | Upstream | Ours | Speedup | ATE upstream | ATE ours |
|---|---|---|---|---|---|
| MIO01 hand puncher 1 | 297.8 s | 245.7 s | 1.21× | 30.4 cm | 34.1 cm |
| MIO02 hand puncher 2 | 208.8 s | 178.3 s | 1.17× | 72.7 cm | 69.3 cm |
| MIO03 hand shooter easy | 202.5 s | 174.7 s | 1.16× | 3.7 cm | 4.1 cm |
| MIO04 hand shooter hard | 263.6 s | 216.5 s | 1.22× | 3.3 cm | 10.6 cm* |
| MIO05 inspect easy | 232.5 s | 197.2 s | 1.18× | 1.5 cm | 1.4 cm |
| MIO06 inspect hard | 182.9 s | 158.4 s | 1.15× | 1.8 cm | 1.8 cm |
| MIO07 mapping easy | 111.3 s | 98.2 s | 1.13× | 1.3 cm | 1.3 cm |
| MIO08 mapping hard | 39.8 s | 36.1 s | 1.10× | 2.3 cm | 2.1 cm |
| Beat Saber | 545.4 s | 463.5 s | 1.18× | 1.4 cm | 1.5 cm |
| Pistol Whip | 651.4 s | 516.0 s | 1.26× | 1.4 cm | 1.3 cm |
| Thrill of the Fight | 1028.5 s | 913.0 s | 1.13× | 1.8 cm | 1.9 cm |
| **Total** | **3764 s** | **3198 s** | **1.18×** | | |

\*A one-off. Three more runs per build gave 2.8–3.5 cm for upstream and 2.8–3.1 cm for ours, with identical per-metre error (RPE). Normal-mode OKVIS is not deterministic.

The hand-puncher sequences are poor for both builds; OKVIS struggles with fast punching motion.

### Long run

The Thrill of the Fight clip ends at rest, so we made a 23.6-minute sequence by playing it forward, backward, forward, backward. Gyro readings are negated with the bias kept, accelerometer readings are unchanged, and the images are reused. Repeated images make loop closure easy, so the accuracy is optimistic for both builds.

| | Upstream | Ours |
|---|---|---|
| Wall time | 2:16:27 | 1:38:14 (1.39×) |
| Processing time ÷ clip length | 5.8× | 4.2× |
| ATE, final trajectory | 1.75 cm | 1.85 cm |
| RPE per metre | 1.67 cm / 0.35° | 1.68 cm / 0.38° |

The speedup grows with length: 1.13× on the 5.9-minute original and 1.39× at four times that. On the Monado clips, which are 0.5–6 minutes long, the database never gets large enough for the loop-closure changes to dominate. Production clips are long.

## Caveats

- The production patches, `publish_state_only` and the explicit Schur ordering, slowed the 54 fps fisheye Monado data down, so the Monado comparison runs without them.
- The overlap fix is the only output-changing commit. All other changes keep known upstream bugs as they are, because the goal was identical output. A separate audit lists those bugs (velocity rotation after a loop closure, a NaN reprojection-error gate, a deadlock on frame gaps, and others). Fixing them will change output and needs its own accuracy check.
