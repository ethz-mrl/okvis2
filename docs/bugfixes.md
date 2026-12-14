# Fixing known OKVIS2 bugs

The speedup work kept output identical, so it left known upstream bugs in place. This branch fixes them. On the 25-minute production clip the result runs 6% faster, mostly because loop-closure candidate filtering now works as intended. On the Monado data, accuracy is unchanged within run-to-run noise.

The baseline everywhere is the speedups branch (see [speedups.md](speedups.md)). All numbers are from the same arm64 machine.

## What changed

Every fix is applied unconditionally, as its own commit, and was built, unit-tested and run on the 30-second deterministic clip.

| Area | Fix |
|---|---|
| Threading | Blocking mode deadlocked when a frame gap filled the IMU queue: the frame waited for IMU that could not be queued. The queue now waits for space, and popping signals it. A Monado sequence with 2 s of frames removed used to hang; it now completes. |
| | The loop-closing flag is set before the full-graph thread starts, not inside it, so the realtime thread cannot miss it. |
| | Removed an unreachable IMU-term sync loop. |
| Loop-closure sync | Synced velocities are rotated with the corrected orientation of the reference frame, not left in the old frame. |
| | Landmarks of keyframes dropped without co-observations during a loop closure are marked for sync. |
| Landmarks | A landmark is not marked initialised when none of its observations passes the 2.5 px gate (the quality formula gave ~1 in that case). |
| | Re-seeding a landmark behind the camera uses the 3D distance, not the homogeneous 4-vector norm. |
| | Landmark IDs are never reused. |
| | An eliminated non-keyframe stores its own velocity, not the keyframe's. |
| IMU | Appended IMU segments are integrated at the term's linearisation point, as the bias correction assumes. |
| | End-point interpolation is correct when both ends fall inside one IMU interval (upstream PR #26). Defensive; production does not reach it. |
| Frontend | The map-matching reprojection error is averaged over matches. A thread with no matches made it NaN, which disabled the large-error RANSAC check. |
| | `runRansac3d2d` returns failure for fewer than 10 correspondences; it returned `int(n)`, i.e. true. |
| | A camera with a single loop-closure inlier no longer makes the descriptor-distinctiveness check NaN, which had disabled it. |
| | 2D-2D RANSAC decides outlier removal per camera; one camera's success no longer removes another camera's points. |
| | A failed back-projection resets the right frame's bearing vector. |
| | DBoW non-max suppression works on entry ids. It mixed ids, positions and score-order indices, so suppression barely worked and neighbours were wrong. |
| Camera model | `RadialTangentialDistortion8::undistort` reports failure when the iteration leaves the model's range, hits a singular Jacobian, or ends away from the solution; it used to report success if any iterate came close. |
| | `ReprojectionError` uses the projection status. Invalid projections (undefined keypoint) give zero residual; points behind the camera get zero Jacobians but keep their residual, which outlier checks rank by. |

New unit tests cover the IMU interpolation, the undistortion failure and the DBoW filter.

## Production clip (25 min, 30 fps, production config)

| Build | Wall time | Loop closures added | Loop-closure descriptor matchings |
|---|---|---|---|
| Speedups branch | 1:18:18 | 147 | 352,866 |
| Bug fixes | 1:13:30 (−6%) | 61 | 162,385 |

With non-max suppression working, far fewer candidate keyframes reach verification, and fewer redundant loop closures are added. There is no ground truth for this clip. The final trajectories differ by at most 53 cm; two output-preserving builds of the speedups branch already differ by 62–67 cm, because normal-mode OKVIS is not deterministic.

## Monado SLAM dataset

Same headless runner and config as in speedups.md. One run per build; the four sequences with ATE differences above 0.5 cm were run three more times per build.

| Sequence | Ours | Bug fixes | ATE ours | ATE bug fixes |
|---|---|---|---|---|
| MIO01 hand puncher 1 | 245.7 s | 253.4 s | 28–36 cm | 20–58 cm |
| MIO02 hand puncher 2 | 178.3 s | 186.9 s | 67–76 cm | 72–84 cm |
| MIO03 hand shooter easy | 174.7 s | 179.4 s | 4.1 cm | 4.1 cm |
| MIO04 hand shooter hard | 216.5 s | 223.6 s | 2.8–3.1 cm* | 3.5 cm |
| MIO05 inspect easy | 197.2 s | 206.3 s | 1.4 cm | 1.6 cm |
| MIO06 inspect hard | 158.4 s | 160.0 s | 1.8 cm | 2.0 cm |
| MIO07 mapping easy | 98.2 s | 105.1 s | 1.3 cm | 1.5 cm |
| MIO08 mapping hard | 36.1 s | 37.5 s | 2.1 cm | 2.0 cm |
| Beat Saber | 463.5 s | 483.5 s | 1.5 cm | 1.4 cm |
| Pistol Whip | 516.0 s | 537.7 s | 1.3–2.5 cm (median 1.6) | 1.5–2.5 cm (median 1.6) |
| Thrill of the Fight | 913.0 s | 823.3 s | 1.9 cm | 1.8 cm |
| **Total** | **3198 s** | **3197 s** | | |

\*Excluding the 10.6 cm one-off noted in speedups.md.

Accuracy is the same within noise. The hand-puncher sequences fail for both builds; MIO02 is somewhat worse with the fixes, but per-metre error (RPE) is unchanged. Most sequences run 3–5% slower: re-integrating every IMU term whenever the bias moved costs this at 1000 Hz, where keyframe-to-keyframe terms hold thousands of samples (MIO05: 191–195 s without it, 202 s with it). That change has since been reverted (see below). Thrill of the Fight, the longest sequence, is 10% faster from the loop-closure filtering.

### Long run (4× Thrill of the Fight, 23.6 min)

| | Ours | Bug fixes |
|---|---|---|
| Wall time | 1:38:14 | 1:40:24 |
| ATE, final trajectory | 1.85 cm | 1.73 cm |
| RPE per metre | 1.68 cm / 0.38° | 1.73 cm / 0.39° |

Fewer loop closures do not cost accuracy here, on a clip that revisits the same places many times.

## Second round (final audit)

| Fix | Where |
|---|---|
| Live IMU propagator interpolated the end sample at the wrong time within one IMU interval (same as #22) | `Propagator::appendTo` |
| `ImuError::append` compared its iterator against another deque's `end()` | `ImuError.cpp` |
| RadialTangential and Equidistant `undistort` latched success (same as #9) | camera models |
| `backProject` built its Jacobian from uninitialised memory on failure | `PinholeCamera.hpp` |
| A keypoint matched by several landmarks counted once per landmark in loop-closure verification | `verifyRecognisedPlace` |
| `n0_W + n0_W` typo in the divergent-ray check | `matchToMapByThreadUnitialised` |
| First-frame race: each camera thread set up every camera's extractor | `detectAndDescribe` |
| NaN overlap for frames with no detections | `overlapFraction` |

Short production clip (13 min, 3641 frames), against the first round:

| | First round | Second round |
|---|---|---|
| Wall time, normal mode | 12:07 | 11:34 |
| Loop closures added, normal / reproducible | 485 / 475 | 448 / 370 |
| Final trajectory, mean / max difference, reproducible | | 0.62 / 1.16 cm |
| Same, against the code before any fix | 0.58 / 0.94 cm | 0.34 / 0.83 cm |

The clip has no ground truth; the trajectory moves by less than run-to-run noise in normal mode (about 1 cm). Fewer loop closures come from the stricter match count. These short-clip numbers were taken with the halving change described below, which has since been reverted.

### Duplicated observation information: kept as designed

Observations shared between a frame turned into a pose-graph node and a frame that stays active are used twice: once inside the new pose-graph edge and once as live reprojection errors. The code comments say this information is halved, but the code never does it. A fix that halved it (and merged it back when edges are expanded) was tried and reverted.

The OKVIS2 paper ([arXiv:2202.09199](https://arxiv.org/abs/2202.09199), Section V-D.1) describes the duplication as deliberate: it "introduces an inconsistency by design", accepted because it still beats pose-graph edges with identity weights. It never mentions halving. On Pistol Whip in reproducible mode, halving left ATE unchanged and worsened drift:

| | RT ATE | Final ATE | Final RPE per metre |
|---|---|---|---|
| Duplicated, as in the paper (kept) | 2.07 cm | 1.75 cm | 1.56 cm |
| Halved (reverted) | 2.02 cm | 1.67 cm | 1.81 cm |

### IMU re-integration gate: kept as designed

Upstream re-integrates an IMU term after a bias change only if it holds fewer than 50 samples; longer terms use the first-order bias correction, and the final batch optimisation re-integrates everything. Re-integrating every term whenever the bias moved was tried and reverted. The paper (Section V-B) adopts Forster-style pre-integration precisely to keep "evaluation tractable for any number of IMU samples", so the gate is a deliberate cost trade-off, not a bug. On Monado it cost 3–5% runtime with no measurable accuracy change.

Pistol Whip, reproducible mode, after both reverts:

| | RT ATE | Final ATE | Final RPE per metre |
|---|---|---|---|
| First round | 2.00 cm | 1.65 cm | 1.45 cm |
| Second round, halving reverted | 2.07 cm | 1.75 cm | 1.56 cm |
| Final: halving and re-integration reverted | 1.83 cm | 1.55 cm | 1.47 cm |

## Not fixed

Driver-side issues from the audit and two speculative items (S3, S4) are out of scope.
