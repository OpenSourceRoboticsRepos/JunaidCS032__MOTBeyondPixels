---
venue: ICRA
year: 2018
repo: JunaidCS032__MOTBeyondPixels
url: https://github.com/JunaidCS032/MOTBeyondPixels
commit: 8bf3c41
paper: "Beyond Pixels: Leveraging Geometry and Shape Cues for Online Multi-Object Tracking"
languages: MATLAB
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/prepare_inputs.py, docker/run_eval.py, docker/octave/bp_track.m, docker/octave/polybool.m
base_image: ubuntu:22.04
gpu_required: "no"
data: downloaded KITTI tracking labels/calib/oxts (~10 MB, public); RRC detections recovered from the repo's results/train/0005.txt and 0001.txt; authors' Data/ archive unavailable (Google Drive 404)
demo: GNU Octave runs the upstream geometric tracker (3D-3D/3D-2D cues + Hungarian) on KITTI train seq 0005 (297 fr) and 0001 (25 fr), with cue ablations, zero-ego-motion variant and a 2D-IoU baseline; TrackEval CLEAR-MOT vs KITTI GT
run_command: docker build -t osrr/junaidcs032__motbeyondpixels:demo . && docker run --rm --name osrr_motbp osrr/junaidcs032__motbeyondpixels:demo
result: partial
result_detail: Octave re-run (3D3D+3D2D, no appearance) seq 0005 MOTA 95.43/IDS 17 vs authors' saved result 95.68/IDS 14 (1211/1217 links identical; zero-ego-motion 1212/1217, seq 0001 191/191); full 21-seq Table I/III not reproducible (Data/ archive gone)
fixes: Data.tar.gz on Google Drive is 404 -> detections recovered from results/train/*.txt, K from KITTI calib, ego-motion from KITTI oxts instead of ORB-SLAM; appearance (CNN) cue dropped; MATLAB polybool (Mapping Toolbox) replaced by a minimal convex-clipping shim; Octave polyarea([]) error handled; headless driver instead of imshow/fill demo script; TrackEval for KITTI CLEAR-MOT
image_size: 1.26 GB
build_minutes: 2
work_minutes: 30
date: "2026-12-06"
---

## Summary

The repository is a MATLAB implementation of a two-frame online multi-car tracker for KITTI Tracking. Detections are associated by the Hungarian algorithm on a weighted sum of 3D-3D (ground-plane cuboid overlap), 3D-2D (projected cuboid vs. box) and 2D-2D appearance (CNN feature) scores. All inputs (RRC detections, ORB-SLAM poses, calibration, CNN features, images) were to come from `download_data.sh`, but that Google Drive file now returns **404**, and no fork or mirror has it. The repo's own saved outputs (`results/train/0005.txt`, the whole sequence, and `0001.txt`, frames 1-25) contain every RRC detection of every frame, so the detection inputs could be recovered for these two training sequences. Calibration and ego-motion were taken from the public KITTI tracking files: oxts GPS/IMU, metric, instead of the monocular ORB-SLAM trajectory. The appearance cue was dropped because its features are not available anywhere.

The unmodified upstream geometry and association functions run under GNU Octave 6.4. The only toolbox gap was `polybool` (Mapping Toolbox), replaced by a small convex-polygon clipping shim. On seq 0005 the re-run gives MOTA 95.43 / IDS 17 against 95.68 / IDS 14 for the authors' saved result on the same detections. 1211 of 1217 frame-to-frame links are identical. With zero ego-motion the match is 1212/1217, and seq 0001 matches exactly (191/191). The paper's full-train-set Table I/III numbers (21 sequences, plus the appearance cue) and the test-server Table II cannot be reproduced without the Data archive, hence **partial**.

## Repository

- `src/main_script_train.m` / `main_script_test.m`: demo loops over 25 frames of train seq 1 / test seq 2, with interactive plotting. They write `results/<split>/<seq>.txt`.
- `src/propagateDetections.m`, `getBoundingVolume.m`, `generateScoreMatrices.m`, `get3D3DMatchScore.m`, `get3D2DMatchScore.m`: the geometric cues. `generate2D2DScoreMatrix.m`: the appearance cue. `third_party/munkres.m`: Hungarian.
- There is no evaluation code in the repo, no Docker files, and no deep-learning code. The networks (RRC detector, keypoint network) were run offline by the authors, and their outputs were supplied in `Data/`.
- Weights in the scripts: `[c33 c32 c22 cvp] = [0.6 0.4 0.2 0]`. The ego-motion is the ORB-SLAM translation difference scaled by `1.72/44`. GitHub issue #7 notes that this motion "seems too small" (maintainer: "missing a division operator").

## Steps

1. Read README, scripts and issues. `download_data.sh` uses `gdown.pl` for Drive id `1ZR1qEf2qjQYA9zALLl-ZXuWhqG9lxzsM`. Python `gdown` reports "Cannot retrieve the public link", and `curl https://drive.google.com/uc?export=download&id=...` returns **Error 404 (Not Found)**. No fork (checked all, max size ~1.4 MB) or GitHub code search hit has the data. The Dropbox `results_test.zip` (authors' KITTI test submission, 29 seqs) still downloads, but test labels are not public.
2. Noticed that `generateDataForKITTIEvaluation` writes *every* detection with its assigned id. So `results/train/0005.txt` (297 frames, 1277 rows) and `results/train/0001.txt` (25 frames, 206 rows) give the full RRC detection lists, in the original row order, for those frames. These are used as tracker input, and the authors' ids serve as a reference.
3. Downloaded the public KITTI tracking `data_tracking_label_2.zip`, `data_tracking_calib.zip` and `data_tracking_oxts.zip` from the KITTI S3 bucket (no sign-up). K comes from P2, the same as the upstream `calib_all_train.txt` rows. For ego-motion, `prepare_inputs.py` takes the oxts poses (pykitti convention), maps them to the camera through `R_rect*Tr_velo_cam*Tr_imu_velo`, and sets `motion_i = translation(T_cam(i+1)^-1 T_cam(i))` in metres. Mean ego speed is 10.9 m/s on seq 1.
4. `docker/octave/bp_track.m`: a headless copy of the `main_script_train.m` loop with the same constants, yaw prior, sigma_3D and `score > 0` Hungarian rule. It calls the upstream functions unchanged. The appearance weight is unavailable, and an optional plain 2D-IoU score serves as the baseline.
5. Octave gaps:
   - `polybool` (MATLAB Mapping Toolbox) does not exist in Octave. Added `docker/octave/polybool.m`, which handles intersection of convex polygons only (Sutherland-Hodgman). That is all the code needs, because the inputs are convex hulls and rectangles.
   - First run: `error: shift: X must not be empty ... polyarea ... get3D3DMatchScore`. Octave's `polyarea([])` errors where MATLAB returns 0, so the shim now returns a zero-area polygon for empty intersections.
   - Everything else (`convhull` 2D/3D, `containers.Map`, `deg2rad`, `munkres.m`, `dlmwrite`) worked as-is.
6. Evaluation: TrackEval (pinned 12c8791), Kitti2DBox, class car, with the KITTI DontCare/occlusion handling. Boxes are shifted by -1 px and frames by -1, as in the authors' submission files. For seq 0001 the GT was cropped to frames 0-24.
7. Built the image (1.6 min, load average ~16 from parallel replications) and ran the demo (2 min 14 s wall, load average 11-17).

## Result

From `docker run --rm osrr/junaidcs032__motbeyondpixels:demo`. Host load average was 11-17 (other replications running), and Octave speed was 12-15 fps on seq 0005.

```
[prepare] seq 0005: 297 frames, 1277 detections, ego speed mean 12.3 m/s (max 19.3)
[bp_track] /out/bp_3D3D+3D2D_0005.txt: 297 frames, 1277 detections, 60 track ids, 25.1 s (11.8 fps)
run (seq 0005, 297 fr)         MOTA   MOTP   Rcll   Prcn    MT    PT    ML    TP    FP   IDS  FRAG   IDF1   HOTA
----------------------------------------------------------------------------------------------------------------
authors_released_result       95.68  90.32  97.26  99.57    32     1     0  1171     5    14    12  92.61  85.28
bp_3D3D+3D2D                  95.43  90.32  97.26  99.57    32     1     0  1171     5    17    12  92.44  85.12
bp_3D3D+3D2D_noEgoMotion      95.43  90.32  97.26  99.57    32     1     0  1171     5    17    12  92.10  84.76
bp_3D3D_only                  94.35  90.32  97.26  99.57    32     1     0  1171     5    30    12  90.84  84.20
bp_3D2D_only                  94.85  90.32  97.26  99.57    32     1     0  1171     5    24    12  77.48  74.35
baseline_2D_IoU_hungarian     95.93  90.32  97.26  99.57    32     1     0  1171     5    11    12  93.53  85.93
[demo] MOTA authors_released=95.68  octave_rerun(3D3D+3D2D)=95.43  diff=-0.25

run (seq 0001, 25 fr)          MOTA   MOTP   Rcll   Prcn    MT    PT    ML    TP    FP   IDS  FRAG   IDF1   HOTA
authors_released_result       95.93  89.53 100.00  96.09    13     0     0   172     7     0     0  98.01  87.41
bp_3D3D+3D2D                  95.93  89.53 100.00  96.09    13     0     0   172     7     0     0  98.01  87.41
bp_3D2D_only                  92.44  89.53 100.00  96.09    13     0     0   172     7     6     0  87.18  79.30
baseline_2D_IoU_hungarian     95.93  89.53 100.00  96.09    13     0     0   172     7     0     0  98.01  87.41
[demo] RESULT: PASS
```

Link agreement with the authors' saved ids. A link is a detection in frame f+1 that carries the same id as a detection in frame f.

| run | seq 0005 common/authors | seq 0001 |
|---|---|---|
| 3D3D+3D2D, oxts ego-motion | 1211/1217 | 190/191 |
| 3D3D+3D2D, zero ego-motion | 1212/1217 | 191/191 |
| 3D3D only | 1194/1217 | 189/191 |
| 3D2D only | 1199/1217 | 184/191 |
| 2D IoU baseline | 1214/1217 | 190/191 |

Comparison with the paper:
- **Table III (RRC ablation, whole train set):** combining cues lowers ID switches. Our seq 0005 shows the same ordering among the geometric cues: 3D-3D only gives 30 IDS, 3D-2D only 24, and 3D-3D+3D-2D 17 (the authors' saved result has 14).
- **Absolute numbers:** MOTA 95.4-95.7 on seq 0005 and MOTP ~90 are consistent in magnitude with the paper's train-set 91.4 / 89.83. Per-sequence numbers are not directly comparable with the 21-sequence aggregate.
- **2D-IoU baseline:** a plain 2D-IoU Hungarian baseline, which the paper does not report, does as well or better on these easy sequences (IDS 11 on seq 0005).
- **Not reproducible:** the appearance cue, the full train-set aggregates, and Table II (test server).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/JunaidCS032__MOTBeyondPixels.git
cd JunaidCS032__MOTBeyondPixels
docker build --progress=plain -t osrr/junaidcs032__motbeyondpixels:demo .
docker run --rm --name osrr_motbp osrr/junaidcs032__motbeyondpixels:demo
# keep outputs:  -e OUT=/out -v $PWD/out:/out   ; one sequence: -e SEQS=5
```

## Limitations / notes

- **Data:** the authors' `Data/` archive (Google Drive) is gone, so only train seqs 0005 (complete) and 0001 (frames 1-25) can be run. Their detections come from the authors' own saved outputs. The other 19 training sequences and all test sequences have no recoverable inputs, apart from the test-set submissions in the Dropbox zip, which have no public labels.
- **Missing cues and substitutes:**
  - The appearance (2D-2D CNN keypoint feature) cue is unavailable and was dropped; c22 = 0.
  - Shape-pose (Table IV) is not implemented in the released code either; only a zero-weight viewpoint term exists.
  - Ego-motion uses KITTI oxts (metric) instead of the authors' scaled monocular ORB-SLAM.
- **Ego-motion is effectively zero in the authors' runs:** the zero-ego-motion variant reproduces the authors' saved ids exactly on seq 0001 and best on 0005. This supports issue #7: the released `1.72/44` scaling makes the ego-motion almost zero.
- **`polybool` is a minimal port:** it handles convex intersection only, not a general Mapping Toolbox replacement.
- **Harmless Octave message:** Octave 6.4 prints `error: ignoring const execution_exception& while preparing to exit` after each `octave-cli --eval`; it does not affect results.
- **CPU only:** no GPU needed; no neural network is run.
- **Evaluator:** TrackEval Kitti2DBox replaces the original python2 KITTI devkit, with which it is metric-compatible.
