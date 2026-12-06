# OSRR replication of MOTBeyondPixels (ICRA 2018, "Beyond Pixels: Leveraging
# Geometry and Shape Cues for Online Multi-Object Tracking").
# MATLAB code run with GNU Octave (no MATLAB licence needed), CPU only.
#
# Build:  docker build -t osrr/junaidcs032__motbeyondpixels:demo .
# Run:    docker run --rm --name osrr_motbp osrr/junaidcs032__motbeyondpixels:demo
#         (env SEQS="5 1" selects KITTI train sequences; only 0005 (full) and
#          0001 (frames 1-25) have recoverable detections)
# Output: CLEAR-MOT table per sequence and "[demo] RESULT: PASS|FAIL".
#
# The authors' Data/ archive (download_data.sh, Google Drive) is gone (404),
# so detections are recovered from results/train/*.txt, K and ego-motion
# (oxts instead of ORB-SLAM) come from public KITTI tracking files fetched
# below, and the CNN appearance cue (2D-2D) is not available.
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        octave python3 python3-numpy python3-scipy git curl unzip ca-certificates \
    && rm -rf /var/lib/apt/lists/*
# TrackEval (KITTI 2D box CLEAR/HOTA evaluation), pinned
RUN git clone https://github.com/JonathonLuiten/TrackEval.git /opt/TrackEval \
    && cd /opt/TrackEval && git checkout 12c8791 && rm -rf .git
ENV PYTHONPATH=/opt/TrackEval
# Public KITTI tracking labels / calibration / oxts (~10 MB)
RUN mkdir -p /opt/kitti && cd /opt/kitti \
    && for f in data_tracking_label_2.zip data_tracking_calib.zip data_tracking_oxts.zip; do \
         curl -fsSLO https://s3.eu-central-1.amazonaws.com/avg-kitti/$f; done \
    && unzip -q data_tracking_calib.zip 'training/*' && unzip -q data_tracking_oxts.zip 'training/*' \
    && rm data_tracking_calib.zip data_tracking_oxts.zip
COPY . /opt/MOTBeyondPixels
WORKDIR /opt/MOTBeyondPixels
CMD ["/opt/MOTBeyondPixels/docker/run_demo.sh"]
