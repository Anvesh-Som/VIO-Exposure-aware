# RESEARCH LOG (exposure-aware VIO)

## 2026-12-08 session 1
- Reproduction job 8808457 (first try 8808442 failed only because vio.sif did not exist yet). Do not touch repo/ or scripts/ until it ends.
- SPLIT, fixed before any tuning: dev = mocap-shake, mocap-6dof, mocap-desk; held-out = mocap-shake2, mocap-desk2, mocap-3d-trans, mocap-1d-trans.
  Held-out trajectories are run only for the final frozen variants.
- Raw-data statistics (|gyro| at image time x exposure x f=748; bias not removed; an upper-bound style estimate of rotational streak). Looked at for all 7
  sequences, inputs only, no trajectory result:

  | seq | exposure ms p5/50/95 | gyro rad/s p50/95 | streak px p50/90/99 |
  |---|---|---|---|
  | 1d-trans | 2.8/3.3/4.0 | 0.06/0.13 | 0.1/0.3/0.5 |
  | 3d-trans | 2.0/2.7/3.6 | 0.17/0.34 | 0.3/0.6/0.8 |
  | 6dof | 1.6/2.1/3.0 | 0.29/1.17 | 0.5/1.5/2.5 |
  | desk | 4.1/5.2/6.6 | 0.27/0.57 | 1.0/2.0/2.8 |
  | desk2 | 2.7/3.4/4.6 | 0.26/0.48 | 0.7/1.2/1.7 |
  | shake | 1.6/4.4/10.9 | 1.50/3.45 | 5.2/15.7/23.0 |
  | shake2 | 1.3/3.4/11.2 | 1.77/4.60 | 5.1/19.5/42.1 |

  Consequences: (a) only shake/shake2 can show a substantial rotational-blur effect, the other five are no-harm checks;
  (b) rotation between frames on shake is ~56 px median, ~130 px p95 (w*0.05 s*f), while KLT starts at the previous pixel: gyro-predicted start is a first-class control;
  (c) the first ~20-22 frames of every sequence alternate 0.1 / 19.3 ms exposure (auto-exposure start-up), so early tracks are poor for everybody.

## NEXT STEPS
1. Job 8808457 finishes -> REPRO.md.
2. Stage 0 offline deterministic runner (branch research/exposure-v2).
3. Pseudo ground truth from mocap: noise floor on sharp frames, KLT error vs streak, timestamp offset check.

### Findings while the reproduction job runs
- Work tree for new code: W/dev (clone, branch research/exposure-v2; fetch it into W/repo when the job is done). Stock 6948812: W/stock. Builds without ROS: research/build.sbatch -> W/build/<name>.
- Offline runner ov_msckf/src/run_offline_msckf.cpp: ceres init 1 thread + no wall-clock limit, OpenCV 1 thread, init thread joined; exposure processing activated only after
  the first filter update (identical initial state for all modes).
- Q: can mocap serve as pixel pseudo ground truth? (research/mocap_gyro.py) NO. 50 ms relative rotation, mocap vs gyro, median disagreement 0.23/0.09/0.12 deg
  (shake/6dof/desk) = 3.0/1.2/1.5 px. Sub-pixel corrections are not measurable this way.
- Same script: best-fitting clock offset t_mocap = t_imu + 5.5/6.5/7.5 ms. The team metric ignores it; at 6dof's 5 mm level this matters. Plan: report the team metric AND one
  with this offset (estimated from gyro vs mocap only, independent of any VIO variant).
- Therefore feature-level truth comes from synthetic exposure of real sharp frames with real shake gyro/exposures (research/synth_blur.py).
  Q: how do KLT loss and error (along/across streak) grow with streak, and does gyro start or cross-blur change them?
- Conversion: 1d-trans, 3d-trans, desk2, shake2 failed in job 8808457 because image 0 predates the first IMU sample. Fixed in dev (drop that image); convert them after the job.
- Q (runs/noise_floor): is the runner bit-identical, what is the spread of each existing mode over 8 start frames (0,2..14, all before init), and do the team's modes differ from
  stock and from the modified baseline beyond that spread? Dev sequences only. This 8-start set is the fixed evaluation protocol for all later variants, not a sweep.
- Job 8808457 done. cm: shake 1.0x 5.125 -> full 4.029; shake 0.2x 5.125 -> isotropic 9.631. 6dof full_r1 truncated at t=16.395 of 20.545 s (full prototype ~48 ms/frame mean,
  p95 223 ms per peer check; still processing when SIGINT came 8 s after playback): not comparable, rerun as full_r2 with 30 s drain (job 8809032). Segfaults of all six runs: ROS teardown after SIGINT.
- Dropped images (checked: no other image lacks IMU coverage): image 0 only, in each of 1d-trans, 3d-trans, desk2, shake2. Nothing dropped in shake, 6dof, desk.
- repo/ is now on local branch research/exposure-v2.
- RETRACTED: the mocap clock offset of 5.5-7.5 ms. Rotation minimum is very shallow (0.265 vs 0.279 deg) and VIO positions prefer 0/-11/-8 ms (research/offset_scan.py). Only the team metric is used.
- CORRECTED: 6dof full over ROS stops early (t~16.4 s, twice) also with a 30 s drain. Processing ends when the bag player exits: the slow full prototype was ~4 s behind and undelivered messages were lost. Rerun at 0.5x (runs/ros_mocap-6dof_*_half).
- Offline runner: 9/9 repeats bit-identical; baseline equals ROS (shake 5.125 cm); modified baseline scores the same as stock 6948812 on all three dev sequences.
- Start frames 0..14 are NOT a perturbation (alternating exposure resets tracking; 7 of 8 runs nearly the same). Result there, cm, baseline/full/isotropic: 6dof 0.499/0.455/0.500, desk 0.608/0.795/1.126,
  shake 5.125/4.265/6.078 (medians). New fixed set, replacing 0..14: starts 22,25,...,43 (runs/floor2).
- Synthetic rotational blur (logs/cpu_8808661.log; 124 pairs): robust sd along/across streak, px: L<1 .043/.041, 1-3 .059/.058, 3-6 .078/.070, 6-12 .154/.109, 12-20 .33/.19. Per-frame success KLT -> gyro start -> cross-blur:
  6-12 px 94.5/96.5/99.0 %, 12-20 px 91.9/96.6/98.7 %; cross-blur also cuts 6-12 px along-streak sd .154 -> .107. Caveats: rotation only, translation replaced by one global shift, A has the same source texture.
  Reading: errors stay well below the configured sigma of 1 px, so inflating R to 4..25 px^2 is the wrong direction; blur costs tracks more than accuracy.
- Q (floor2, baseline@td): does online camera-IMU time-offset estimation explain the shake error?
- REPRO.md written. 6dof ROS at 0.5x: 0.499 -> 0.457 cm, 332 poses, complete. All 7 sequences converted and verified.
- Trees: dev = frozen baseline source of build/base; stock = build/stock; repo (research/exposure-v2) = new work, build/v2. Never point an existing build dir at another tree.
- NOISE FLOOR (runs/floor2, logs/cpu_8809356.log; 8 starts 22..43, paired timestamps), mean (sd over starts) cm:

  | dev seq | stock = baseline | full | isotropic | baseline + td estimation |
  |---|---|---|---|---|
  | 6dof | 0.484 (.020) | 0.476 (.009) | 0.489 (.021) | 0.485 (.020) |
  | desk | 0.900 (.122) | 0.879 (.142) | 1.164 (.186) | 0.900 (.120) |
  | shake | 3.979 (.582) | 4.094 (.329) | 4.789 (.404) | 4.180 (.537) |

  Full prototype: no gain beyond the spread on any dev sequence. The single-pair gains in the report are within start-frame variation. Isotropic: worse in mean on all three, clearly on desk and shake.
  Time offset: estimated td ends at 0.07/0.07/0.18 ms and does not reduce the error, so a fraction-of-exposure timestamp offset (ms scale) is ruled out as the cause.
- build/v2 (commit 9468a55) has modes gyro and cross. Independent review running; the dev batch (runs/front1) starts only after it.
- Q (front1): do gyro start and cross-blur beat baseline on dev beyond the spread, and does cross beat gyro?
- Review of 9468a55 (research/review): baseline/isotropic/full byte-identical to build/base (9/9); gyro mode: no defect; signs, flip, bookkeeping correct. cross had two defects, both fixed in the next commit:
  (1) it searched from the rotation-only prediction, but on shake KLT lands a median 13.8 px (p90 30) from it, so cross kept 8.7 % FEWER tracks than gyro (streak >= 3 px); synth_blur.py assumed only N(0,5) px
  translation, so its cross success rates are optimistic. Fix: KLT inliers start at the KLT result (kept if the match fails), others at prediction + median inlier offset, then RANSAC again.
  (2) kernel off-centre by streak/400, bias up to 0.1 px. Fix: sample interval centres.
- Fixed cross verified with the reviewer's tests: synthetic mean bias <= 0.025 px; real shake one-step survival baseline/gyro/cross 74.4/75.2/76.1 %.
- FRONT1 (runs/front1, logs/cpu_8809797.log; v2-baseline byte-identical to base, 24/24), mean (sd) cm baseline / gyro / cross:
  6dof .484(.020)/.482(.016)/.483(.015); desk .900(.122)/.877(.118)/.904(.117); shake 3.979(.582)/3.735(.543)/4.067(.596). NEGATIVE: no gain beyond the spread, cross not better than gyro.
- Q (research/diagnose.py): what dominates the shake error (scale, drift, where in time), and do real backend residuals grow with streak, along it or isotropically?
- DIAGNOSIS (diagnose.py, diagnose2.py, residual_dir.py; dev baselines): shake error is flat over time quarters (after the first), scale +0.5..1.9 %, 1 s window error already 1.3-1.5 cm; fitted GT lever arm/clock explain little on shake.
  Shake tracks: median length 3 frames, 70 observations/frame (min 9), 85 % gate pass (6dof 7 frames/156/96 %).
  Backend residual robust sd vs streak on shake: .41 (<1 px) .44 .49 .58 .79 1.33 (>20 px), i.e. sigma^2 ~ .41^2 + (.046 L)^2. The team rule (2..5 px) is several times too large.
  DIRECTIONAL R REJECTED without a trajectory run: for L < 12 px along/across sd do not differ consistently (.46/.49 at 3-6, .61/.68 at 9-12); only L > 12 px tends to be larger along, few observations.
  Residuals include pose/triangulation error, so this is an effective noise, not pure pixel error.
- Q (noise1): with gyro start, does R = .6^2 + (.05 L)^2 beat constant sigma .6 (control) and sigma 1? s0 = .6 from the gated residual rms (.58) at low streak, a from the fit. Chosen from residuals, not from trajectories.
- NOISE1 (runs/noise1, logs/cpu_8809915.log), mean (sd) cm, baseline s=1 / gyro s=1 / gyro const .6 / gyro .6,.05:
  6dof .484(.020)/.482(.016)/.458(.015)/.457(.009); desk .900(.122)/.877(.118)/.755(.091)/.737(.064); shake 3.979(.582)/3.735(.543)/5.804(3.2)/4.191(.859).
  Paired starts, .6,.05 better than baseline: 6dof 8/8, desk 7/8, shake 4/8. .6,.05 better than const .6 on shake 7/8: exposure weighting is what protects shake when sharp observations are trusted more.
- Q (noise2, last tuning round on dev): (a) slope .1 or .2 instead of .05? Residuals of 3-5 frame tracks underestimate the noise (triangulation absorbs part), so the true slope is probably larger. Control: const .8.
  (b) Is shake starved of features (70 of 200 per frame)? gyro s=1 with histogram equalisation (upstream default, team set NONE), and with fast_threshold 10. Not exposure-specific, kept separate.
- NOISE2 (runs/noise2, logs/cpu_8810145.log), all with gyro start, mean (sd) cm, 6dof / desk / shake:
  s=1 .482/.876/3.737(.543); const .8 .473/.765/4.590(.724); .6,.1 .452/.739/3.980(.849); .6,.2 .459/.696/4.274(.922); (noise1) const .6 .458/.755/5.804, .6,.05 .457/.737/4.191.
  Slope choice: .1 (best 6dof, best shake among s0=.6). No noise model beats s=1 on shake; exposure slope avoids the loss that constant .8/.6 cause there.
  hist 0.454/DIVERGED 1 of 8/4.265; fast10 .482/DIVERGED 3 of 8/3.350(.537). fast10 without divergence: desk median .678, so more features help, shake is feature-starved.
  Divergence: init output is normal, then the first filter update moves the accel bias from ~.02 to .3-1.1 m/s^2 (prior sd up to ~.9, init_dyn_inflation_ba 100). Same signature as the team's isotropic transient.
- EXTRA dev round beyond the announced last one, reason: hist/fast10 acted before init, unlike every other variant. Q (fast1): FAST 10 switched on only after the first update: safe on desk, still better on shake? Is gyro start
  needed (baseline%10 vs gyro%10)? Does the noise model add to it? Then freeze. cross is dropped.
- FAST1 (runs/fast1, logs/cpu_8810346.log), FAST 10 only after the first update, mean (sd) cm, 6dof / desk / shake: baseline .484/.900/3.979(.582); baseline%10 .483/.660/4.282(.857); gyro%10 .474/.642/3.467(.669);
  gyro+.6,.1 .452/.740/3.979(.849); gyro+.6,.1%10 .453/.563/3.354(.518). No divergence. FAST 10 helps shake only together with the gyro start.

## FROZEN (before any held-out run), repo commit = build/v4
- FINAL = gyro+0.6,0.1%10: gyro-predicted KLT start + R = (.6^2 + (.1 L)^2) I + FAST threshold 10, all active after the first filter update.
- Main question: FINAL vs baseline, per sequence, mean over the 8 starts and number of paired starts better.
- Exposure-specific question: FINAL vs gyro+0.6,0%10 (same, constant sigma) and vs gyro%10 (same, sigma 1).
- Also run: stock, baseline, baseline%10, isotropic, full. All 7 sequences in runs/final, every result reported, no change to FINAL afterwards.

## FINAL RESULT (runs/final, logs/cpu_8810459.log; 448 runs), mean / median cm over 8 starts. stock = baseline everywhere.
| seq | baseline | isotropic | full | baseline%10 | gyro%10 | gyro+.6,0%10 | FINAL gyro+.6,.1%10 |
|---|---|---|---|---|---|---|---|
| 6dof (dev) | .484 | .489 | .476 | .483 | .474 | .451 | .453 |
| desk (dev) | .900 | 1.164 | .879 | .660 | .642 | .484 | .563 |
| shake (dev) | 3.979 | 4.789 | 4.094 | 4.282 | 3.467 | 4.652 | 3.354 |
| desk2 (held) | .542 | .554 | .563 | .561 | .557 | .541 | .529 |
| 3d-trans (held) | .625 | .626 | .629 | .622 | .611 | .581 | .583 |
| 1d-trans (held) | .507 | .507 | .507 | .513 | .543 | .391 | .407 |
| shake2 (held) mean | 58.3 | 12.4 | 12.6 | 48.6 | 16.6 | 3140 | 1763 |
| shake2 (held) median | 21.4 | 12.6 | 12.6 | 15.4 | 14.5 | 1070 | 39.5 |
- FINAL FAILS on shake2: 5 of 8 starts above 32 cm, worst 135 m. It stays frozen and is reported as a failure there.
- The team's isotropic inflation and full prototype are the most accurate and most stable on shake2 (10.5-15.1 cm, 8/8 better than baseline), although they do not help on dev. CORRECTION of "no repeatable gain": true on dev only.
- gyro%10 (no exposure noise model) never diverges: shake2 8/8 starts under 25 cm.
- Anything designed from here on is POST-HOC for these 7 sequences and needs fresh data to be claimed.
- Q (shake2 diagnosis): when and why do the small-sigma runs fail: gating, feature loss, or first-update transient?
- SHAKE2 DIAGNOSIS (research/diagnose3.py, start 22): around 12-14 s tracked points drop to single digits and the pose error grows. FINAL then rejects its tracks: gate pass .75-.83 -> .23 -> .00 and it never recovers.
  isotropic keeps .90-.97 (nominal .95), baseline .59-.83, gyro%10 .71-.80. Init and accel bias are not the cause. Under hard motion the filter needs larger R for consistency; small-sigma tuning on calm data removes that margin.
- POST-HOC (runs/posthoc, build/v5, not a validated claim: designed after seeing shake2). Q: can one setting serve calm and violent motion? gyroiso%10 = gyro start + FAST 10 + the team's R rule; gyro+.6,.3%10 = steeper slope.
- POSTHOC (runs/posthoc, logs/cpu_8810640.log), mean cm, baseline / gyro%10 / gyroiso%10 / gyro+.6,.3%10 : 6dof .484/.474/.476/.450; desk .900/.642/.888/.558; shake 3.979/3.467/4.631/4.091; desk2 .542/.557/.557/.501;
  3d-trans .625/.611/.617/.588; 1d-trans .507/.543/.543/.399; shake2 58.3/16.6/12.3/12.7 (median 21.4/14.5/12.4/12.6, no divergence in the last three).
  Slope .3 serves calm and violent motion on these 7 sequences, but it was chosen after seeing shake2. Needs fresh data before it is a claim.

## VALIDATION on fresh data, fixed before download and before any run
- Sequences: TUM-VIE running-easy, running-hard, skate-easy, skate-hard (never used in this project). Mocap ground truth only at the start and end: the project metric (rigid alignment, no scale) on poses with
  ground truth neighbours <= 50 ms apart, so it mostly measures accumulated drift over the recording.
- Candidate: gyro+0.6,0.3%10. Compared with: baseline, isotropic, gyro%10, and the failed frozen gyro+0.6,0.1%10. Same 8 starts, same config, build/v5. No parameter changes whatever the result.
- Success = candidate better than baseline in most paired starts on most sequences, without divergences that baseline does not have.
- FRESH (runs/fresh, logs/fresh_8810684.log), mean / median cm: baseline | isotropic | gyro%10 | gyro+.6,.1%10 | candidate gyro+.6,.3%10
  running-easy 322/321 | 106/105 | 148/145 | 370/404 | 137/81; running-hard 326/353 | 94/92 | 326/263 | 452/503 | 263/275; skate-hard 66/68 | 32/31 | 76/77 | 105/105 | 107/103. skate-easy: conversion failed (timestamps not increasing).
  CANDIDATE FAILS validation (worse than baseline on skate-hard 8/8). The team's scalar rule ISOTROPIC beats baseline in 24/24 runs by a factor 2-3.5. My earlier reading "isotropic inflation is the wrong direction" was wrong outside the short dev sequences.
- Q (sigma): is it the exposure dependence or just a larger sigma? Constant sigma 2 and 3 px (baseline+2,0, baseline+3,0: same coordinates, same activation after the first update) against isotropic, on all mocap sequences and the fresh ones.
  The rule gives 1 px below .75 px streak and 2..5 px above. Constants chosen as the rule's lower plateau and a mid value; no tuning after this.
- skate-easy: image 36 repeats the timestamp of image 35 (followed by a 100 ms gap). Replaced by the midpoint of images 35 and 37; original kept as data/raw/skate-easy/image_timestamps_left.orig.txt. Its pre-registered variants run in runs/sigma (job 8810698).
- SIGMA (runs/sigma, logs/sigma_8810698.log), mean cm baseline s=1 / const 2 / const 3 / isotropic: 1d .507/.728/.913/.507; 3d .625/.647/.674/.626; 6dof .484/.526/.563/.489; desk .900/1.330/1.403/1.164; desk2 .542/.695/.722/.554;
  shake 3.98/4.12/4.43/4.79; shake2 58.3/15.6/16.4/12.4; running-easy 322/152/202/106; running-hard 326/107/87/94; skate-easy 198/109/39/102; skate-hard 66/52/35/32.
  skate-easy other variants: gyro%10 179, .6,.1%10 157, .6,.3%10 114.
  Answer: a larger sigma alone gives most of the gain on hard sequences. The exposure rule beats const 2 on 10 of 11 (not shake) and const 3 on 8 of 11 (not running-hard, skate-easy, shake), and unlike the constants it
  costs almost nothing on calm sequences except desk.
- Q (last run, runs/full_fresh): does the reference-patch refinement of the full prototype add to isotropic on the fresh sequences?
- FULL_FRESH (logs/cpu_8810717.log), mean cm full vs isotropic: running-easy 86/106, running-hard 80/94, skate-easy 156/102, skate-hard 49/32. Mixed, larger spread.
- CORRECTION: by the pre-written criterion slope .3 passes on fresh data (7/8, 7/8, 8/8, skate-hard 0/8); "candidate fails" above was written before skate-easy ran.
- REPORT.md, figures/ratio_to_baseline.png, README section 15 written.

## COORD (user approved 2026-12-08, after DONE): the team report's recommended next experiment
- Q: does the reference-patch location refinement help by itself? New mode coord (build/v6) = refinement of full, configured R (sigma 1 px) for every observation, active after the first filter update. Reference selection unchanged.
- Fixed before the run: all 11 sequences, same 8 starts, compared with baseline. Helps = better than baseline in most paired starts on most sequences, by more than the start-to-start sd. No tuning afterwards.
- Regression check in the same batch: v6 baseline / full / isotropic at start 22 on shake and desk must be byte-identical to the earlier runs.
- COORD RESULT (runs/coord, logs/summary_coord.txt; 6/6 regression runs byte-identical), mean cm baseline -> coord, paired starts better: 1d .507 -> .507 (identical, 0/8); 3d .625 -> .627 (3/8); 6dof .484 -> .481 (5/8);
  desk .900 -> .634 (7/8); desk2 .542 -> .546 (3/8); shake 3.98 -> 3.88 (4/8); shake2 median 21.4 -> 16.4 (5/8, two starts above 1 m, baseline one); running-easy 322 -> 331 (4/8); running-hard 326 -> 377 (1/8);
  skate-easy 198 -> 179 (6/8); skate-hard 66 -> 91 (2/8). NEGATIVE by the pre-written criterion (4 of 11 sequences). The gain of full on violent sequences comes mainly from the inflated R.

## WHY ISO (user request 2026-12-08): why is isotropic worse on shake and desk?
- Existing runs (research/why_iso.py, mean over 8 starts, baseline / isotropic / const2 / const3). Not the start-up transient: cropping the first 10 s keeps the gap (desk .68/.94/1.15/1.20, shake 2.60/3.62/3.53/4.02 cm). Not scale: Sim3 .88/1.16/1.33/1.40, 3.78/4.53/3.75/4.05.
  Accel-bias convergence similar. desk: 1 s length error grows with sigma (.22/.26/.30/.36 cm). shake: 1 s length error identical (2.29/2.30/2.28/2.24).
- Q (runs/split, build/v7, fixed before the run): R acts twice, in the chi2 gate and as update weight. isotropic^gate = rule only in the gate, isotropic^weight = rule only in the update. Which half causes the loss on desk/shake and which the gain on the violent sequences?
  All 11 sequences, 8 starts. Plus constant sigma 4 and 5 on desk and shake: is the shake loss just the noise level (dose response)?
- Q (no new runs): is the shake gap present in most independent time segments or in a few?
- SEGMENTS (research/segments.py, non-overlapping, each aligned on its own): isotropic worse than baseline in 15/16 2 s segments on desk (systematic), 8/11 on shake (1.58 -> 1.69 cm, weak).
- SPLIT (runs/split, logs/split_result.txt; 6/6 regression runs byte-identical), mean cm baseline / isotropic / gate only / weight only: 1d identical; 3d .625/.626/.627/.625; 6dof .484/.489/.479/.492; desk .900/1.164/1.050/.973; desk2 .542/.554/.571/.536;
  shake 3.98/4.79/3.28/5.82; shake2 median 21.4/12.6/14.0/12.5; running-easy 322/106/79/685; running-hard 326/94/68/686; skate-easy 198/102/48/127; skate-hard 66/32/65/107. Constants 2/3/4/5: desk 1.33/1.40/1.50/1.54, shake 4.12/4.43/4.83/4.86.
  shake: the loss comes from the update weight, the gate half helps. desk: both halves hurt. Violent sequences: the gain is mostly the wider gate; down-weighting alone is harmful on running and skate-hard.
- Q (runs/gate, control, fixed before the run): does the gate need exposure, or is any wider gate as good? Constant sigma 2 and 3 in the gate only (baseline+2,0^gate, +3,0^gate), 11 sequences, 8 starts. All 11 sequences have been seen: gate-only is POST-HOC, needs fresh data to be claimed.
- GATE (runs/gate, logs/gate_result.txt), mean cm exposure gate / const 2 gate / const 3 gate: 1d .507/.530/.542; 3d .627/.625/.652; 6dof .479/.471/.466; desk 1.050/1.345/1.389; desk2 .571/.710/.770; shake 3.28/3.29/3.27; shake2 median 14.0/12.3/14.3;
  running-easy 79/54/108; running-hard 68/114/66; skate-easy 48/73/76; skate-hard 65/70/71. Exposure gate better than const 2 on 7/11, const 3 on 8/11, mainly less harm on desk/desk2. Baseline gate pass 6dof .955, desk .895, shake .835, shake2 .687 (nominal .95).
  Open: which tracks the wide gate admits on desk; why skate-hard needs gate and weight together. Gate-only is post-hoc, not validated on fresh data.

## LOWBLUR (work package approved 2026-12-08, diagnosis only): why does the baseline gate reject tracks with little blur?
- Plan, written before running. Window: from 1 s after init to 22 s (shake2 is still afterwards).
  Q1 (existing recordings): do the starting claims hold? Is the IMU saturated on shake2?
  Q2 (gate dump, same baseline run, start 22; 6dof as calm reference): leave-one-out. Re-estimate the clone poses from all OTHER tracks of the same update with a 10x weaker pose prior (P x 100), then test the track again.
     Passes -> track is fine, filter pose overconfident. Still fails -> track itself (wrong match, triangulation). Control for lost test power: same residual length in a random direction.
  Q3 (no filter): frame-to-frame rotation from the tracked points alone against the integrated gyro: error size, and is it explained by gyro scale/misalignment, a time offset, or an exposure-proportional time offset?
- Only if Q2 says "pose overconfident": rerun with IMU noise x10 (gyro only, accel only) to separate the two sensors. Diagnostic, not a candidate setting.
- Q2 RESULT (runs/lowblur, build/v8, logs/loo_*.txt; baseline byte-identical on 4 sequences; recomputed chi2 agrees to 5e-10). Rejected tracks that pass once the other tracks have corrected the pose, prior x100 / x10000 (random control): shake2 streak <2 px .63/.68 (.00/.16),
  2-6 .65/.78 (.08/.11), 6-13 .52/.64, >13 .31/.49; shake .28/.43 (.03/.12); desk .22/.44; 6dof .16/.33. Accepted tracks still pass (.95-1.00). shake2: mostly overconfident pose, less so at heavy blur. shake: mostly the track itself.
- Q4 (runs/lowblur, written before running): which sensor model? Baseline with IMU noise density x10, gyro only (g10) or accel only (a10), on 6dof, shake, shake2, 8 starts, and plain baseline at the same starts. Measured: gate rejection by streak bin, t < 22 s. Not a candidate setting.
- WORK PACKAGE 2 (re-link, stereo) read; right images downloading (data/download_right.sh). Starts after this diagnosis.
- Q3 RESULT (logs/vg_*.txt): vision minus gyro rotation per step, robust sd about 2 mrad on shake/shake2 with a vision formal sd of about 1 mrad, .13 on 6dof. Time offset (.1-.3 ms), exposure-proportional offset and scale/misalignment do not reduce the held-out error on shake/shake2. No gross gyro or timing error; below about 1 mrad (.75 px) not measurable.
- Q4 RESULT (logs/bins_*.txt, gate_time.txt), rejected, mean (sd over 8 starts), base / gyro x10 / accel x10: shake2 all .35(.10)/.22(.01)/.27(.15), streak <2 px .33(.26)/.12(.01)/.19(.24); shake .18/.17/.16; 6dof .03/.03/.03.
  shake2 over time: up to 12 s every setting rejects about 25 % (about a third rescued by the other tracks, so mostly track errors). At 12-18 s the tracked points drop to 1-2 in some frames. Afterwards the baseline rejects 22-100 % at 18-20 s depending on the start, gyro x10 14-16 %.
  Most low-streak tracks of shake2 lie after this dropout (63 of 86 at 18-20 s). accel x10 recovers in 7 of 8 starts; start 31 goes wrong from 4 s on.
- ANSWER: on shake2 low-blur tracks are rejected mainly because of earlier damage plus an overconfident pose after feature dropout; same cause in part of the blurred frames. On shake and early shake2 most rejections are track errors. One-start leave-one-out, IMU x10 is a diagnostic only (it also changes the dynamic initialisation).

## A. RE-LINK (work package 2)
- Offline measurement first (research/relink.py, baseline tracks, t < 22 s). Fixed before running: prediction = gyro rotation + median offset of the 8 nearest surviving points; match on patches blurred with each other's rotation kernel (as in cross); accept if within 20 px of the prediction,
  forward-backward < 1 px, ZNCC > .8 (21 px patch). Tried in the frame of the loss and in the next one. Wrong links are measured by things the acceptance does not use: epipolar distance to the essential matrix of the surviving points; decoys (prediction moved 45-65 px: every acceptance is false); known points (KLT survivors treated as lost).
  Stop A if fewer than 10 % of the lost points inside the image come back, or more than 10 % of the links are wrong after adding an epipolar check (1 px).
- RELINK MEASUREMENT (logs/relink_*.txt). Lost points predicted inside the image: shake 3644, shake2 3272, 6dof 1610. Part of them is not lost by tracking but removed by the OpenVINS 15 px spacing rule (16/13/27 %).
  Linked in the same frame and epipolar < 1 px, without the spacing cases: shake 767 (21 %), shake2 394 (12 %), 6dof 466 (29 %); only where plain KLT failed or went wrong: 333 (9 %), 163 (5 %), 245 (15 %). Decoys accepted 2.0/.9/.1 %, known points > 2 px off .9/1.1/0 %. Passes the stop rule.
  One frame later (after failing in the frame of the loss): 30, 15, 7 links = 1 %, 0 %, 0 %. Without neighbours (dropout frames): 5/27, 2/172.
  DECISION: re-link only in the frame of the loss. No delay, the feature id never leaves the tracker, every measurement enters the database once, so the delay control is not needed.
- RELINK IMPLEMENTED (mode relink, build/v9), dev start 22, baseline -> relink: mean track length 6dof 19.5 -> 23.1, shake 4.27 -> 4.81, shake2 3.12 -> 3.30; linked 22/13/9 % of all lost points; gate rejection .034 -> .038, .166 -> .181, .323 -> .316; frames with < 15 points on shake2 38 -> 37 (dropouts not repaired).

## B. STEREO
- Data: left/right timestamps and exposures identical on all sequences, except one wrong right time label each in skate-easy (36) and skate-hard (26) and one exposure label in skate-hard (1573). The runner uses index, time and exposure of the left image for both.
- OpenVINS splits num_pts over the cameras (200 -> 100 each). Decision before any trajectory score: num_pts 400 and init_max_features 100 (configs/stereo400), so each camera has the mono setting.
- To explain first: with stereo the gate rejects .147 on calm 6dof (mono .034).
- REVIEW of build/v9 code and loo_gate.py (research/review2): no sign/frame/index defect; stereo baseline byte-identical to upstream OpenVINS; old modes identical. Fixed in v10: unsupported stereo modes, bad split values and missing IMU coverage now throw.
  CORRECTION of Q2: the random control was too weak. With a pose-shaped control, rescued vs control on shake2: streak <2 px .63/.68 vs .21/.21 (only 19 rejected tracks), 2-6 px .65/.78 vs .24/.31, all .55/.68 vs .25/.33. So about half (not two thirds) of these rejections are shown to be pose errors. shake .28/.43 vs .20/.31 and 6dof .16/.33 vs .15/.25: hardly above the control.
- Stereo matches of plain OpenVINS against the calibration (research/stereo_check.py): median error .1-.5 px, so calibration is fine (about 1.2 px in the upper right corner), but > 2 px for 32 % (6dof), 12 % (shake), 15 % (shake2, skate-easy) of the pairs: wrong left-right matches, OpenVINS does not check them.
  Added as a separate variant, decided before any trajectory score: stereocheck = new pairs more than 2 px off the calibrated epipolar line stay left-only (after init). Gate rejection on 6dof .163 -> .057, shake .239 -> .206, shake2 .328 -> .269.
- FINAL BATCH 2 (runs/wp2, build/v10), fixed: relink; stereo400 baseline / isotropic / isotropic^gate; stereocheck baseline / isotropic / isotropic^gate; mono baseline and isotropic from runs/sigma. 11 sequences x 8 starts, once. All sequences seen before: development result, not validation.
- Q (full streak, written before running): on tracks seen by both cameras, does rotation + translation streak (stereo depth, filter velocity) rank backend residuals and gate rejections better than the rotation-only streak? Trajectory runs only if the 95 % interval of the difference in rank correlation is above 0 on both shake and shake2.
- FULL STREAK RESULT (logs/full_streak.txt): translation adds about 2 px to a 6-7 px rotation streak (depth about 2 m). Rank correlation with residuals, full minus rotation-only, 95 %: shake [-.019, -.006], shake2 [+.009, +.026], 6dof [+.002, +.043]; gate rejection: shake [-.002, +.014], shake2 [+.002, +.023]. All correlations are small (< .16). Criterion not met: no trajectory runs.

## WORK PACKAGE 3 (user 2026-12-08 16:50, limit 2026-12-09 12:45): training-free, exposure-aware VIO
- HS-ES-VINS front end (Sensors 2026, 26(18), 5849), mode hses; equations from the HTML text, constants of Table 11 from a model-extracted summary (tables are images), not verified in the PDF:
  B = f int|w| over the exposure; R_exp = t/10 ms, R_change = |d log t|/1.0, R_motion = B/2 px, each clipped to [0,3]; risk R = .25 R_exp + .20 R_change + .30 R_motion; q = exp(-R). KLT window 21 (B <= 2), 25 (<= 4), 31; 3 or 4 pyramid levels (inter-frame angle <= or > .03 rad);
  gyro start if angle > .01 rad and B > 1 px; forward-backward < clip(.5 + .3 R_motion, .5, 1.2); 11 px patch: saturated (> 245) share <= .15, ZNCC >= .65, LK residual <= clip(30 q, 8, 30).
  My choices: no gain data on TUM-VIE, so the gain term is dropped; |dA| instead of dA; adaptive GFTT quality has no counterpart (OpenVINS uses FAST 20, unchanged); OpenVINS RANSAC afterwards; active after the first filter update like every mode. Midpoint timestamps are already used by TUM-VIE.
- Q1: hses alone, and hses + per-point backend rule (hsesiso, hsesiso^gate): do they add up? shake, shake2, 6dof first as a sanity check, then all 11 sequences once.
- WP2 RESULT (runs/wp2, logs/wp2_result.txt has the full table), mean cm, mono / mono iso / relink / stereo / stereo iso / stereo gate: 3d .596/.597/.600/.539/.539/.539; 6dof .483/.489/.477/.410/.416/.408; desk .899/1.164/.802/.838/1.074/.976; desk2 .519/.529/.490/.365/.320/.319; shake 3.99/4.79/3.80/3.04/3.96/3.00;
  shake2 median 21.4/12.6/21.8/8.4/5.6/5.3 (t < 21 s 17.2/9.7/18.6/9.6/6.3/6.2); running-easy 321/106/276/28.9/50.0/39.3; running-hard 323/93/218/53.9/62.9/54.8; skate-easy 197/102/210/33.0/27.9/31.0; skate-hard 65/32/61/38.6/39.0/38.6. 1d-trans: stereo does not initialise in most starts. The epipolar check changes little.
  A negative (no repeatable gain, dropouts not repaired). B: stereo removes most of the error; the exposure rule on top helps on shake2, skate-easy, desk2, hurts on running, shake (iso), desk.
- CANDIDATES for the one method (two web searches, no training-free filter paper with blur as velocity measurement found):
  | candidate | measured problem | nearest paper | cheapest falsifying test | simplest baseline |
  |---|---|---|---|---|
  | a. blur as velocity measurement: gyro gives the rotation part of the streak, cross-blur consistency of two frames (A*k_b = B*k_a) gives v | dropout, velocity drift | Image as an IMU (learned), MBA-VO | offline: is the cross-blur error smaller at the true velocity than at 0 and at -v; estimate against mocap | filter velocity |
  | b. expected information loss from exposure, gyro, depth: separate gate and calibrated weight through a dropout | gate rejects 16-32 %, overconfidence | adaptive covariance VIO | constant wide gate, inflation when few points | same |
  | c. exposure-integrated mean projection | none measured | continuous-time VIO | arithmetic: 50 rad/s^2 x (10 ms)^2 / 24 x 748 px = .16 px | midpoint | -> dropped, too small |
  | d. gate tracks against the pose corrected by the other tracks (consensus) | overconfident pose after dropout | 1-point RANSAC EKF (Civera 2010) | loo_gate.py, positive on shake2 | IMU noise x10 | -> known idea, exposure adds little |
- FALSIFYING TEST for a (research/blurvel.py, best case on purpose: depth and poses from the stereo run): adjacent frames, patches of tracked points, local warp from the poses, free shift/gain/offset per patch, streak = rotation (gyro) + translation (v/depth). Pipeline check: rotation streak scaled by .7/1/1.3 must be best at 1.
  Go on only if the true velocity beats both 0 and -v in > 70 % of the pairs with >= 3 px streak, and the estimated velocity is closer to mocap than 15 cm/s (median), the level of the mono filter in violent motion.
- blurvel.py first version INVALID: rotation streak x1.3 beat x1 in about half the pairs, the cost prefers more blur, and on hand shaking the translation usually lengthens the streak. Replaced by a total-least-squares cost in the Fourier domain; extra control: pairs where the translation shortens the streak.
- FALSIFYING TEST a, valid version (streak >= 3 px, shake / shake2): rotation x1 beats x.7 in 94/94 %, x1.3 in 95/97 % (cost is unbiased now); true velocity beats 0 in 95/90 %, -v in 100/94 %. So the translation part of the blur is measurable without learning. But |v - mocap| median 69/118 cm/s (stereo filter 6/12); best-determined direction 18/20 cm/s. Pairs where translation shortens the streak: too few to test.
  Criterion (15 cm/s) NOT met -> stopped. Structural reason: the method needs the same patch in two frames, and then the displacement over 50 ms measures v/depth about 10x better than the streak over 5 ms; in a dropout there is no patch pair.
- HSES RESULT (runs/hses), mean cm mono / hses / hses+iso / hses+gate (mono iso, mono gate in runs/sigma, split): 1d .507/.615/.615/.615; 3d .625/.621/.621/.621; 6dof .484/.487/.491/.494; desk .900/.760/1.262/1.103; desk2 .542/.491/.533/.578; shake 3.98/7.23/10.3/9.13; shake2 median 21.4/1566/645/990;
  running-easy 322/429/87/68; running-hard 326/502/128/121; skate-easy 198/189/81/128; skate-hard 66/50/218/63. Its checks get stricter with blur: on shake 49 % of the points survive them (residual check and ZNCC), median 20 points per frame instead of 66. Better than mono iso/gate only for running-easy and skate-easy (iso): the two do not add up in general.
- CHOSEN METHOD "blame" (attribution of an inconsistency). A large innovation can mean a wrong pose or a wrong measurement; a filter cannot tell from the innovation alone. Exposure x gyro gives an independent prior on the measurement side: sharp point -> blame the pose, blurred point -> blame the measurement.
  Model per update: track j has Student-t noise (nu = 4) with exposure scale R = s0^2 + (a L)^2; pose prior lambda P, lambda >= 1 by evidence maximisation (|y|^2 / effective dof, y = prior-whitened correction). EM, 10 iterations. No hard gate, no threshold, no training.
  Constants from the measured residual curve .41^2 + (.046 L)^2, corrected for the dof that triangulation absorbs in 3-frame tracks (x 1.4): s0 = .6, a = .065. Not tuned.
  Near work: Student-t / variational Kalman filters (heavy-tailed process and measurement noise), adaptive covariance inflation, 1-point RANSAC EKF. New part: exposure decides the attribution.
  Controls: same without exposure (constant .8 px = rms of the rule at L = 8 px; constant .6); without lambda; without Student-t is not meaningful (no gate). Dev = shake, shake2, 6dof, 8 starts. Go to the 11 sequences if blame beats mono baseline and is not worse than the no-exposure version on shake and shake2.
- BLAME DEV 1 (runs/blame_dev, build/v12, old mode identical): lambda (pose side) FAILS: clamped at >= 1 and applied to the whole covariance at every update, it ratchets up (max 2e5) and the filter explodes, with or without exposure. Dropped.
  Without lambda (Student-t + exposure scale, no hard gate), on the shortened common time range: 6dof .476 -> .419 (7/8), shake 3.75 -> 3.51 (5/8), shake2 median 18.8 -> 12.6 (8/8).
- Q (blame_dev2, before running): is it the exposure scale or only the soft gate? Student-t (nu 4, no lambda) with .6,.065 against constant .6, .8 and 1.0. Same three sequences, 8 starts.
- BLAME DEV 2 (full time range), mean cm mono / t exposure / t const .6 / .8 / 1.0: 6dof .484/.421/.421/.428/.434; shake 3.98/3.43/3.35/3.37/3.44; shake2 median 21.4/13.1/12.7/13.1/13.4. The soft gate gives the gain; exposure adds nothing on dev, and the result hardly depends on sigma.
- Q (runs/robust, 11 sequences x 8 starts, fixed): t exposure (.6,.065), t const 1 (only the hard gate replaced), t const .6. Does exposure add anything on running / skate? How does the soft gate compare with the exposure rules (iso, gate)?
- ROBUST RESULT (runs/robust, logs/robust_result.txt), mean cm mono / iso / gate / t exposure / t const 1 / t const .6: 1d .507/.507/.507/.399/.394/.399; 3d .625/.626/.627/.568/.581/.568; 6dof .484/.489/.479/.421/.434/.421; desk .900/1.164/1.050/.724/.752/.721; desk2 .542/.554/.571/.435/.476/.435;
  shake 3.98/4.79/3.28/3.43/3.44/3.35; shake2 median 21.4/12.6/14.0/13.1/13.4/12.7; running-easy 322/106/79/61/53/61; running-hard 326/94/68/64/67/63; skate-easy 198/102/48/58/61/58; skate-hard 66/32/65/64/64/60.
  All three t versions have a lower mean than mono on all 11 sequences (t const .6: at least 6/8 starts everywhere). Exposure scale adds nothing (t exposure = t const .6). isotropic stays better on skate-hard, gate-only on skate-easy and shake.
  Reading: the exposure rules mostly compensated for the hard chi2 gate. The residual of a track says more about its error than the predicted streak.
- Q (blame_fe, before running): exposure can only help where there is no residual yet, i.e. in tracking. Do extra points from an exposure-aware front end help once the backend does not throw them away? t const .6 with relink and cross (both use exposure kernels) against t const .6 with gyro start (no exposure) and plain KLT. shake, shake2, 6dof, 8 starts.
  Go on to 11 sequences only if an exposure front end beats BOTH plain and gyro in mean on shake and shake2.
- FRONT END WITH SOFT GATE (logs/blame_fe_result.txt; build/v13 fixes a crash of cross when no inlier is left), mean cm t plain / t gyro / t relink / t cross: 6dof .421/.421/.423/.422; shake 3.35/3.34/3.04/3.00; shake2 12.4/12.3/13.8/13.1. Exposure front ends better on shake, worse on shake2: criterion not met, stopped.
- FINAL METHOD (frozen): mono baseline KLT, no hard chi2 gate, Student-t track weights nu = 4, constant sigma .6 px (OV_BLAME=4,0 OV_EXPOSURE_NOISE=.6,0). "t const .6". Exposure adds nothing to it, so the image-blur control (variance of Laplacian against exposure) has no effect to explain and is not run.
- Q (runs/robust_stereo): does the soft gate also replace the exposure rule with stereo? stereo400, t const .6 and t exposure, 11 sequences, 8 starts.
- VALIDATION, fixed before the download: TUM-VIE bike-easy and slide (never used here). Variants: mono baseline, isotropic, isotropic^gate, t const .6, t exposure; starts 22..43, build/v13, same config as the other sequences, mono. Run once, after the code review.
  Success = t const .6 better than mono baseline in at least 6 of 8 starts on both sequences, and no divergence that the baseline does not have. Exposure question: t exposure against t const .6. Ground truth only at the start and end of these recordings, so mainly drift.
- STEREO + SOFT GATE (job 8815200, logs/cpu_8815200.log), mean cm stereo / stereo t const .6: 3d .539/.528; 6dof .410/.365; desk .838/.567; desk2 .365/.318; shake 3.04/3.11; shake2 median 8.4/5.9; running-easy 28.9/31.9; running-hard 53.9/52.4; skate-easy 33.0/35.0; skate-hard 38.6/34.8.
  Lower on 7 of 10 (8/8, 8/8, 8/8, 7/8, 8/8, 5/8, 8/8 starts), higher on shake, running-easy, skate-easy. Exposure version the same within noise except shake2 (median 5.5). Unlike mono, not a gain everywhere.
- Validation data ready: bike-easy 5765 images, slide 3934 images (job 8815206). Not run yet, waiting for the review.
- REVIEW of OV_BLAME=4,0 (research/review3): no implementation bug; independent Python EM matches. It is mean-field variational Bayes, not exact Student-t marginalisation. The covariance becomes more overconfident (normalised displacement error 19 -> 31 shake, 14 -> 22 shake2): claim accuracy, not consistency. Same prior, not same first pose.
  Start 22 only, cm shake / shake2: hard 1 px 4.04/18.2, hard .6 px 7.32/250, t 1 px 3.08/13.1, t .6 px 3.02/11.9: the gain is the soft gate. No code change, so build v13 is used for the validation.
- VALIDATION RESULT (runs/valid, once, logs/valid_result.txt, logs/valid_gate.txt), mean m baseline / isotropic / gate / t const .6 / t exposure: slide 327/310/339/1.67/1.65 (t 8/8, range .77-2.6 m); bike-easy 2713/2722/2731/883/860 (t 8/8, but every variant diverges).
  Criterion met by the letter. Only slide is a real success: in the tube (80-90 s) about 10 points are left; afterwards about 100 clear points are tracked, the hard gate rejects 94-97 % until the end (start 22), the soft gate recovers. Same mechanism as shake2.
  bike-easy: no dropout (minimum 36 points), exposure < .2 ms outdoors, so no blur; all variants lose the velocity from about 90 s (riding). The soft gate does not repair this; cause not examined. Timing and calibration set checked, no data error found. Exposure: no effect.

## WORK PACKAGE 4 (user 2026-12-08 18:45: "之前说的ABC都尝试一下")
All 13 sequences have been seen now (slide and bike-easy included): everything below is development.
- A, fixed before the run (runs/abc_a, build/v13): reference-patch refinement + soft gate. coord~4,0+0.6,0 against soft gate .6 (isolates the refinement); full~4,0 against soft gate 1 px (the original method with the soft gate).
  Refinement stays in the method if coord + soft gate beats the soft gate in >= 6/8 starts on at least 6 of the 11 known sequences. slide and bike-easy reported separately.
- C, design (before running): soft gate + online IMU noise scale q. The earlier lambda scaled the whole P, also the unobservable global position and yaw that no update can reduce, so it ratcheted. Now only the IMU white noise (gyro, accel variance) of the next propagation is multiplied by q; bias random walks unchanged.
  After each update: q <- max(1, q (nu + |y|^2) / (nu + d)), y = prior-whitened correction from the soft-gate update, d = its expected squared length (trace of I - C), nu = 4 as before. Few tracks -> d small -> q holds. No training, no exposure, no new tuned constant.
  OV_BLAME="4,2,1" = adaptive, "4,0,q" = fixed q. Controls: fixed q = 10 and 100 (sigma x3.2, x10): is online estimation needed at all?
  Dev: 6dof, shake, shake2, slide, bike-easy, 8 starts. Go to all 13 if the adaptive version has a lower median than the soft gate on shake2 and bike-easy, is not more than 5 % worse (mean) on 6dof and shake, and slide stays below 3 m in all starts. One version, no tuning.
- B, literature (pages read, partly as model summaries): RDIC-MSCKF (Machines 2026, 14(9), 1004): adapts visual noise from tracking risk and pre-gate innovations, chi2 gate kept, no training. Xue et al. (IEEE TAES 2023): one adaptive scalar visual noise per update, variational, chi2 test kept. LBDU-VIO (arXiv 2609.39125): learned IMU noise from the IMU, for visual outages.
  None was found to describe "dropout -> overconfident -> the gate locks out good tracks". Three searches, not a systematic review. Adaptive noise in an MSCKF and Student-t filters are known.
- B, Q fixed before running (research/lockout.py; mono baseline, 13 sequences, starts 22, 31, 40): is a gate lockout normally preceded by a dropout?
  Dropout = frame with < 15 tracked points at least 3 s after the first pose. Lockout = 2 s window with > 80 % of >= 10 tracks rejected; onset = first such window after 5 s without one. Count onsets with a dropout in the 5 s before, against the share of all windows with a dropout in the 5 s before (chance level).
  Claim supported if most onsets over the sequences have a dropout before them and that is at least twice the chance level.
- B2, fixed before the download: other datasets. TUM-VI slides1, slides2 (closed tube slide), room1; UZH-FPV indoor_forward_9 and _10 (racing drone). Mono left camera, OpenVINS calibration files, everything else as the TUM-VIE config. A 1 ms placeholder exposure (the methods tested do not use it). 8 starts (22..43), once, after C is decided.
  Variants: baseline, soft gate .6, and the C version if it passes. Success = better than baseline in >= 6/8 starts on at least 4 of 5 sequences, and no divergence that the baseline does not have.
- A RESULT (logs/abc_a.txt), soft gate .6 -> + refinement, mean cm (starts better): desk .721 -> .566 (8/8), skate-easy 57.9 -> 51.4 (7/8), skate-hard 59.7 -> 49.3 (7/8); shake 3.35 -> 3.15 (5/8), desk2 .435 -> .425 (5/8), 6dof, running-hard, slide, bike-easy about equal, 1d identical; worse: 3d .568 -> .572 (2/8), shake2 12.4 -> 13.8 (1/8), running-easy 61 -> 97 (2/8).
  3 of 11 reach 6/8: criterion (6 of 11) NOT met. full + soft gate 1 px: 3 of 11 as well (6dof, desk, skate-hard), shake 3.44 -> 4.34 worse.
- B RESULT (logs/cpu_8815899.log), lockout onsets with a dropout in the 5 s before: running-hard 3/3, running-easy 4/6, skate-hard 3/6, slide 4/6, skate-easy 0/3, bike-easy 0/18 -> 14 of 42 (14 of 24 without bike-easy; the starts share the same events). Chance level 52-62 % on running and skate-hard, 19 % on slide. None on the mocap sequences, shake2 included (24-34 % rejected, never locked).
  Claim NOT supported as a general rule. Lockout is real on the long sequences, but a dropout is the clear trigger only on slide.
- C RESULT (logs/abc_c.txt): adaptive q FAILS. It runs away (q up to 1e14) and diverges on shake, shake2, slide, bike-easy; better only on 6dof. The innovations stay too large whatever q is, because their excess is not IMU noise. Stopped, no tuning.
  Control, fixed q = 10 (IMU white noise sigma x3.2) + soft gate: 6dof .421 -> .411, shake 3.29 -> 3.00 (4/8), shake2 12.4 -> 8.9 (8/8). q = 100 is worse on shake.
- Q (before running): is the soft gate needed if the IMU noise is simply set larger? configs/imu10 = white noise densities x sqrt(10). Hard gate + imu10, soft gate + q 10, 13 sequences x 8 starts. q = 10 was a control value fixed before the run, not tuned; choosing it now is post hoc.
- B2 amended before any run on the new data: variants baseline, hard gate + imu10, soft gate .6, soft gate .6 + q 10. Same criterion for each of the last three.
- FOUND while preparing B2: the TUM-VIE config uses accel 1.2e-3 / 2.29e-5 (white / bias walk) and gyro 8.45e-5 / 1.20e-6. The OpenVINS TUM-VI config of the same lab uses 2.8e-3 / 8.6e-4 and 1.6e-4 / 2.2e-5: white noise x2.3 / x1.9, bias walk x38 / x18. On bike-easy |ba| stays at .06 during the whole divergence.
  So the overconfidence may simply come from IMU noise parameters that are too small. Q (before running): configs/imutumvi = the four TUM-VI values on the 13 TUM-VIE sequences, with the hard gate and with the soft gate. Values taken over, not tuned.
- IMU NOISE RESULT (logs/imu_noise_vie.txt), mean cm hard / hard + TUM-VI noise / soft / soft + TUM-VI noise: 1d .507/.390/.399/.396; 3d .625/.604/.568/.568; 6dof .484/.442/.421/.414; desk .900/1.040/.721/.795; desk2 .542/.490/.435/.420; shake 3.98/2.80/3.35/2.64; shake2 median 21.4/10.0/12.7/8.7 (hard + TUM-VI: one start 56 m);
  running-easy 322/147/61/53; running-hard 326/78/63/59; skate-easy 198/25.6/57.9/28.6; skate-hard 65.6/27.6/59.7/22.3; slide 32709/34.5/167/21.6; bike-easy 271286/34600/88346/1341.
  Changing only the IMU noise beats the original baseline in 8/8 starts on 11 of 13 (7/8 on shake2 with one divergence; desk 0/8). On top of it the soft gate has the lower mean on 11 of 13 (not 1d, skate-easy). Much of the earlier gains compensated for too small IMU noise.
- B2 RESULT (logs/imu_noise_other.txt, new datasets, once), hard / hard imu10 / soft / soft q10: slides1 147/102/80/90; slides2 394/648/375/415; room1 6.84/6.77/6.46/7.27; uzh-9 64.5/72.1/72.7/66.4; uzh-10 35.8/46.4/33.7/49.3. Soft gate: 8/8, 8/8, 7/8, 2/8, 5/8 -> 3 of 5, criterion (4 of 5) NOT met. x10 on configs that are already inflated hurts: the problem is specific to the TUM-VIE config.
- Q (last one, before running; runs/abc_e): with the TUM-VI IMU noise, does exposure still help? isotropic and full against hard; coord + soft .6 and soft .6,.065 against soft. 13 sequences x 8 starts. A variant helps if it is better than its counterpart in >= 6/8 starts on at least 7 of 13 sequences.
- EXPOSURE WITH TUM-VI IMU NOISE (logs/abc_e.txt), sequences with >= 6/8 starts better than the counterpart: isotropic 3 of 13 (running-easy, running-hard, skate-easy), full 4 (+ 6dof), soft + refinement 4 (6dof, desk, running-easy, skate-easy), soft + exposure noise 5 (1d, 3d, running-easy, running-hard, skate-easy, mostly < 10 % gain). Criterion (7 of 13) NOT met by any.
  isotropic is worse in 8/8 on desk, shake, skate-hard, slide. The earlier 32/32 of isotropic on running/skate holds only against the baseline with the small IMU noise; now 24/32.
- Open: stereo, HS-ES, relink and all other earlier tables use the small IMU noise and were not rerun.

## WORK PACKAGE 5 (user 2026-12-08 19:50: "三个你都做一下"): exposure method, in three steps. All baselines use the TUM-VI IMU noise (configs/imutumvi).
- STEP 1, fixed before running: how much does blur cost? Real frames of 3d-trans, 6dof, desk, desk2 (native streak median <= 1 px) and shake (already 5 px) re-exposed with the real gyro to 10, 20, 30, 40 ms (TUM-VIE auto exposure stops at 19.25 ms). Rotation only, no added noise, constant scene brightness. Native images = approximate upper limit of any deblurring.
  Blur matters if at 20 ms the hard or the soft gate is >= 20 % worse (mean) than on the native images in >= 6/8 starts on at least 3 of 5 sequences. Also tracked points per frame, to separate lost points from inaccurate points.
- STEP 2, same images, 8 starts, all with the soft gate, compared with the soft gate on the same images:
  keep points: cross (blur-matched KLT from the gyro prediction; control gyro = prediction only) and relink (blur-matched search for lost points); refine points: coord. Also isotropic against the hard gate. Success = better in >= 6/8 starts on at least 3 of 5 sequences at 20 ms, and again at 30 ms.
  exposure control (simulation): light levels dim / dark = 1000 / 200 electrons at gray 255 for 20 ms, read noise 5 e, brightness normalised. Fixed 5, 10, 20 ms against adaptive: exposure = 6 px / (748 px * gyro rate in the 10 ms before the exposure), clipped to 2..20 ms (causal; the native exposure is the lower limit).
  Success = better than the best fixed exposure of that light level in >= 6/8 starts on at least 3 of 5 sequences.
- STEP 3: real dark data, never used: bike-night and floor2-dark (bike-dark is not on the server, 404). Once, after step 2: hard, soft, isotropic, full, and every step 2 method that passed (if none: cross, relink, coord + soft for the record). Success = better than the soft gate in >= 6/8 starts on both.
- STEP 1 RESULT (logs/blur2.txt, blur_points.txt), mean error x native at 10/20/30/40 ms. hard: 3d .96/.97/.98/1.07; 6dof .99/1.12/1.08/1.25; desk .97/1.23/1.57/1.77; desk2 1.08/1.49/1.52/2.18; shake 2.2/4.3/594/no init in some starts. soft: 3d .98/.98/.97/1.11; 6dof 1.03/1.04/.98/1.18; desk 1.10/1.12/1.54/1.84; desk2 1.29/1.58/1.75/2.46; shake 1.8/3.4/98/no init.
  Criterion MET (hard gate at 20 ms: desk, desk2, shake, 8/8 each). Points per frame fall moderately on slow sequences (40 ms: desk 79 -> 52, desk2 131 -> 100) and strongly on shake (10/20 ms: 70 -> 52/35, frames with < 15 points 2 -> 28/52). On desk2 the error grows at 20 ms with almost all points kept (131 -> 122): there the points are less accurate or biased, not lost. Initialisation also sees the blurred images.
- STEP 2 RESULT (logs/blur_result.txt), sequences with >= 6/8 wins against soft at 10/20/30 ms (5 sequences), 40 ms (4, without shake): gyro 2/1/1, 0; cross 1/1/3, 2; relink 2/0/3, 3; refine 2/2/2, 2. isotropic against hard 0/0/1, 1 and 0-2/8 on desk and desk2 everywhere. Criterion (3 of 5 at 20 and at 30 ms) NOT met by any.
  cross on shake: 4.79 -> 3.15 (10 ms), 8.82 -> 5.41 (20 ms); gyro alone 4.01, 7.63. But cross is worse on 6dof (0/8 at 30 and 40 ms). The synthetic blur is exactly the rotation model that cross and relink use: favourable to them.
  Exposure control: best fixed = 10 ms in dim light; adaptive wins clearly only on shake (soft 4.70 -> 3.27, 8/8), loses on 6dof and desk2. In the dark no clear winner. NOT met. Against 20 ms (what auto exposure does in the dark) adaptive wins 7/8 (dim) and 7/8 (dark) on shake with the soft gate, little elsewhere.
- STEP 3 list (no method passed, so cross, relink, coord + soft for the record; gyro as control). Added before running: gyro, cross, relink + soft on the 13 known real sequences with the TUM-VI IMU noise, because the synthetic blur favours them. Helps if >= 6/8 against soft on at least 7 of 13.
- STEP 3 RESULT (logs/dark_result.txt), median, real dark data: bike-night (m) hard 872, isotropic 681, full 909, soft 185, gyro 457, cross 149 (5/8), relink 34 (6/8), refine 68 (5/8): every run fails. floor2-dark (cm) hard 124, isotropic 591, full 367, soft 174, gyro 187, cross 199, relink 766, refine 980: no method helps, the soft gate has a higher median than the hard gate.
  Criterion (>= 6/8 against soft on both) NOT met by any. The images are almost black: few trackable points, streak > 6 px in only 11 / 17 % of the frames.
  Known real sequences, TUM-VI noise, >= 6/8 against soft: gyro 3, cross 3, relink 5 of 13 (desk, desk2, running-hard, skate-easy, bike-easy). Criterion (7) NOT met. cross does not repeat its synthetic gain on real shake (2.48 -> 2.98, 2/8). slide is worse with all three.

## WORK PACKAGE 6 (user 2026-12-08: no camera / mocap available -> analysis project; "开始"): does the conclusion depend on the IMU noise values?
- Fixed before running (runs/grid, build/v14). TUM-VIE calibration values times: white noise sigma x 1, 2, 4, 8; bias walk sigma x 1, 20, 100 (12 settings, TUM-VI is about x2, x18-38). Methods: hard, isotropic, full, soft .6, soft .6 + refinement. 13 sequences, starts 22, 28, 34, 40. This is a sensitivity study, not a search for a better number.
- Error per run = RMSE capped at 10 m. Score of a setting = geometric mean over sequences and starts. A method beats another on a sequence if it is better in >= 3 of 4 starts.
- "Exposure gives no general gain over a reasonable baseline" stands if BOTH hold: (a) at every setting whose hard-gate score is within 10 % of the best hard-gate score, isotropic and full each beat hard on fewer than 7 of 13 sequences;
  (b) with the setting chosen per method by leave-one-sequence-out, the geometric mean error of isotropic and of full is not more than 5 % below hard. The same two numbers are reported for soft against hard and for soft + refinement against soft.
- GRID RESULT (logs/grid_result.txt, runs/grid.npy; 3120 runs, none short). (a) only one setting is within 10 % of the best hard score (white x4, walk x100): isotropic 2/13, full 4/13. Over all 12 settings at most 5/13. HOLDS. (b) leave-one-sequence-out: isotropic / hard 1.013, full / hard .977 (limit .95). HOLDS.
  At the original values isotropic and full look 27 and 26 % better than hard (score 16.5 -> 12.1, 12.2). Without shake2 (one divergence of hard dominates the ratio) isotropic is 12 % and full 9 % worse than hard.
  soft / hard .831, 9/13 (.93 without shake2). It beats hard on 12/13 at the original values but only 5-9/13 from white x4 on. Refinement / soft 1.041, 4/13.
  Caveats: the best values lie at the edge of the grid (walk x100); one estimator, one dataset; 4 starts per sequence share the same recording.
