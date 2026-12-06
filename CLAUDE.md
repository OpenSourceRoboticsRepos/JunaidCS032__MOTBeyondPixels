# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

MATLAB code for the ICRA 2018 paper "Beyond Pixels: Leveraging Geometry and Shape Cues for Online Multi-Object Tracking" (Sharma, Ansari, Murthy, Krishna). It is a two-frame, online tracking-by-detection tracker for **cars** on KITTI Tracking. Consecutive frames are associated with the Hungarian algorithm (`third_party/munkres.m`) on a weighted sum of pairwise scores:

- **3D-3D**: each detection's box bottom-centre is back-projected onto the road plane (`n=[0 1 0]`, camera height `h=1.72 m`), and a canonical car cuboid (4.3x2x2 m) is placed there and inflated by `sigma_3D`. Query cuboids are moved by the ego-motion. The score is the overlap in the XZ (ground) plane (`get3D3DMatchScore`).
- **3D-2D**: the propagated query cuboid is projected into the next image, and the score is its overlap with the next frame's 2D box (`get3D2DMatchScore`).
- **2D-2D (appearance)**: the cosine similarity of 4096-d CNN keypoint-network features (`generate2D2DScoreMatrix`). The features are in `Data/Features2D_mat`.
- A viewpoint term is present but weighted 0.

Default weights in `src/main_script_*.m`: `[c33 c32 c22 cvp] = [0.6 0.4 0.2 0]`. A link is kept if the assigned score is > 0. Otherwise the detection gets a new ID.

## Layout

- `src/main_script_train.m`, `src/main_script_test.m`: the demo scripts. They loop over frames 1..25 of train seq 1 / test seq 2, draw with `imshow`/`fill`, and write `../results/<split>/<seq>.txt` with rows `frame(1-based) id x1 y1 x2 y2 0.9`.
- `src/propagateDetections.m`, `getBoundingVolume.m`, `generateScoreMatrices.m`, `get3D*MatchScore.m`: the geometry cues.
- `results/train/0005.txt` (the full 297 frames), `results/train/0001.txt` (25 frames) and `results/test/0002.txt`: the authors' saved outputs. They contain every RRC detection of each frame.
- `download_data.sh`: fetches `Data/` (RRC detections, ORB-SLAM poses, calib, CNN features, images) from Google Drive. **This link is dead (404) as of 2026.**
- MATLAB dependencies: `polybool` (Mapping Toolbox), plus `convhull`, `polyarea` and `containers.Map`.

## Docker (OSRR replication)

Files added for the replication: `Dockerfile`, `.dockerignore`, `docker/` (none of them are upstream).

```bash
docker build -t osrr/junaidcs032__motbeyondpixels:demo .
docker run --rm --name osrr_motbp osrr/junaidcs032__motbeyondpixels:demo     # ~2 min CPU
docker run --rm -e SEQS=5 -e OUT=/out -v $PWD/out:/out osrr/junaidcs032__motbeyondpixels:demo
```

- The image is Ubuntu 22.04 + GNU Octave 6.4, TrackEval (pinned at 12c8791), and the public KITTI tracking labels, calib and oxts (about 10 MB, downloaded at build time).
- `docker/octave/polybool.m`: a minimal Octave stand-in for the Mapping Toolbox `polybool`. It does convex intersection with Sutherland-Hodgman clipping. An empty result is returned as a zero-area polygon, because Octave's `polyarea([])` errors.
- `docker/octave/bp_track.m`: a headless copy of the main-script loop. It calls the unmodified upstream functions. Arguments: weights `[c33 c32 c22 ciou]`, where `ciou` is a plain 2D-IoU baseline and `c22` is ignored because the features are unavailable.
- `docker/prepare_inputs.py`: recovers the detections from `results/train/<seq>.txt`, takes K from KITTI P2, and computes metric ego-motion from the oxts (GPS/IMU) in place of ORB-SLAM.
- `docker/run_eval.py`: KITTI Car CLEAR-MOT, Identity and HOTA metrics via TrackEval Kitti2DBox.
- `docker/run_demo.sh`: runs on seq 0005 (all frames) and seq 0001 (frames 1-25). It covers several cue combinations, a zero-ego-motion variant, the 2D-IoU baseline and the authors' saved result. It prints `[demo] RESULT: PASS` if the re-run 3D3D+3D2D tracker's MOTA is within 5 points of the authors' saved result.
- Octave 6.4 prints a harmless `error: ignoring const execution_exception& while preparing to exit` after each `--eval` run.
