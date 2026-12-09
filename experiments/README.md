# Experiments behind the slides (TUM-VIE, OpenVINS, CPU only)

Everything here was run on the UMIACS cluster. Scripts use absolute paths (`W=/fs/gamma-projects/FFD3D/Junhui/vio_exposure_20261208`); change `W` to run elsewhere.
The C++ changes are in this branch (`ov_msckf`, `project_tools/run_offline.sh`), see the top-level README for the environment variables.
Raw data, converted bags and per-run trajectories (14 GB) are not in git.

- `REPORT.md`: all results and conclusions (Chinese). The newest sections are at the top.
- `RESEARCH_LOG.md`: every question, criterion (fixed before running) and result, in order.
- `research/`: experiment and evaluation scripts; `*.list` = the run lists, `batch.sh` runs a list, `cpu.sbatch` / `build.sbatch` for Slurm.
- `configs/`: OpenVINS configs. `imutumvi` = TUM-VI IMU noise values (used by baseline and ours in the slides); `wXbY` = IMU noise sweep (white noise x X, bias walk x Y).
- `logs/`: result tables printed by the scripts. `results/grid.npy`: errors of the IMU noise sweep (sequence, start, method, setting).
- `slides/`: the deck (`VIO_exposure_slides_gif.pptx`), its build scripts and media.

## Our method (slides 5-8)
```bash
OV_BLAME=4,0 OV_EXPOSURE_NOISE=0.6,0.065 OV_EXPOSURE_CONTROL=baseline build/v14/run_offline_msckf configs/imutumvi/<seq> data/raw/<seq> state.txt 22
```
`OV_BLAME=4,0`: Student-t track weights (nu = 4), no chi2 gate. `OV_EXPOSURE_NOISE=0.6,0.065`: sigma^2 = 0.6^2 + (0.065 L)^2, L = predicted smear (gyro over the exposure). Baseline: same command without the two variables.

## Slide -> source
| slide | what | script | result |
|---|---|---|---|
| 3 | discarded tracks vs smear | `slides/rec.sh`, `slides/stats.py` | printed |
| 6 | lamp photos vs predicted smear | `slides/lamps.py`, `slides/media2.py` | `slides/media/lamp*` |
| 7 | point error vs smear | `slides/resid.py` | printed |
| 9 | running-easy trajectory video | `slides/traj.py`, `slides/media.py` | `slides/media/run.mp4` |
| 10, 11 | 12 sequences, ablation | runs in `research/abc_q.list`, `abc_e.list`; `research/imu_noise.py`, `research/abc.py`, `slides/starts.py` | `logs/imu_noise_vie.txt`, `logs/abc_e.txt`, REPORT.md table |
| 12 | when blur hurts (re-exposed frames) | `research/reblur.py`, `blur2.py`, `blur_points.py`; photos `slides/ana.py` | `logs/blur2.txt`, `logs/blur_points.txt` |
| 13 | heavy blur stress test | `slides/ours_blur.sh` + `ours_blur.list`, `slides/blur_eval.py` | `results/blur_eval.txt` |
| 14 | IMU noise sweep (3120 runs) | `research/grid.list`, `research/grid.py` | `logs/grid_result.txt`, `results/grid.npy` |
| 15 | overconfident filter | `research/review3/` | RESEARCH_LOG.md, "REVIEW of OV_BLAME" |

Rebuild the deck: `slides/make.sh` (needs node with pptxgenjs and the pptx skill scripts; see the script).
