#!/usr/bin/env python3
"""Build tracker inputs for one KITTI tracking train sequence (OSRR replication).

The authors' Data/ archive (RRC detections, ORB-SLAM poses, CNN features) is no
longer downloadable (Google Drive 404). We rebuild the inputs from public data:
  * detections: the RRC boxes stored in the repo's own result file
    results/train/<seq>.txt (the upstream script writes EVERY detection of every
    frame with its track id, so the per-frame detection list is recoverable;
    row order within a frame == order in the original detections.mat).
  * K: P2 from KITTI data_tracking_calib (same rows the upstream script reads
    from calib_all_train.txt).
  * ego-motion: KITTI GPS/IMU (oxts), metric, instead of the scaled monocular
    ORB-SLAM trajectory. motion_i = translation part of T_cam(i+1)^-1 T_cam(i).

usage: prepare_inputs.py <repo> <kitti_dir> <seq> <out_dir>
"""
import math
import os
import sys

import numpy as np


def read_calib(path):
    c = {}
    for line in open(path):
        parts = line.replace(':', ' ').split()
        if parts:
            c[parts[0]] = np.array([float(x) for x in parts[1:]])
    return c


def oxts_poses(path):
    rows = np.loadtxt(path)
    er = 6378137.0
    scale = math.cos(rows[0, 0] * math.pi / 180.0)
    poses = []
    for r in rows:
        lat, lon, alt, roll, pitch, yaw = r[:6]
        tx = scale * lon * math.pi * er / 180.0
        ty = scale * er * math.log(math.tan((90.0 + lat) * math.pi / 360.0))
        Rx = np.array([[1, 0, 0], [0, math.cos(roll), -math.sin(roll)], [0, math.sin(roll), math.cos(roll)]])
        Ry = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0], [-math.sin(pitch), 0, math.cos(pitch)]])
        Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
        T = np.eye(4)
        T[:3, :3] = Rz @ Ry @ Rx
        T[:3, 3] = [tx, ty, alt]
        poses.append(T)
    return poses


def h(m34):
    T = np.eye(4)
    T[:3, :] = m34.reshape(3, 4)
    return T


def main():
    repo, kitti, seq, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
    os.makedirs(out, exist_ok=True)
    res = np.loadtxt(os.path.join(repo, 'results', 'train', '%04d.txt' % seq))
    det = res[:, [0, 2, 3, 4, 5]]  # frame(1-based) x1 y1 x2 y2
    np.savetxt(os.path.join(out, 'det_%04d.txt' % seq), det, fmt='%g')
    nf = int(det[:, 0].max())

    cal = read_calib(os.path.join(kitti, 'training', 'calib', '%04d.txt' % seq))
    K = cal['P2'].reshape(3, 4)[:, :3]
    np.savetxt(os.path.join(out, 'K_%04d.txt' % seq), K, fmt='%.6f')

    Rrect = np.eye(4)
    Rrect[:3, :3] = cal['R_rect'].reshape(3, 3)
    T_cam_imu = Rrect @ h(cal['Tr_velo_cam']) @ h(cal['Tr_imu_velo'])
    poses = oxts_poses(os.path.join(kitti, 'training', 'oxts', '%04d.txt' % seq))
    T_w_cam = [P @ np.linalg.inv(T_cam_imu) for P in poses]
    rows = []
    for i in range(1, nf):  # 1-based frame i -> i+1  == KITTI frames i-1 -> i
        rel = np.linalg.inv(T_w_cam[i]) @ T_w_cam[i - 1]
        rows.append([i] + list(rel[:3, 3]))
    rows = np.array(rows)
    np.savetxt(os.path.join(out, 'motion_%04d.txt' % seq), rows, fmt='%g')
    speed = np.linalg.norm(rows[:, 1:], axis=1) * 10.0
    print('[prepare] seq %04d: %d frames, %d detections, ego speed mean %.1f m/s (max %.1f)'
          % (seq, nf, len(det), speed.mean(), speed.max()))


if __name__ == '__main__':
    main()
