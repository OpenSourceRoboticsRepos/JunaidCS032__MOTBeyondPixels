#!/usr/bin/env python3
"""KITTI tracking (Car) CLEAR-MOT evaluation of upstream-format result files
with TrackEval's Kitti2DBox (a re-implementation of the KITTI devkit).

usage: run_eval.py <kitti_dir> <seq> <nframes> <work_dir> name=result.txt [...]
Result rows: frame(1-based) id x1 y1 x2 y2 score  (written by the upstream
generateDataForKITTIEvaluation). Boxes are shifted by -1 px and frames by -1,
as in the authors' own KITTI submission files (results_test.zip).
"""
import os
import sys
import zipfile

import numpy as np
import trackeval


def main():
    kitti, seq, nframes, work = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
    runs = [a.split('=', 1) for a in sys.argv[5:]]
    sq = '%04d' % seq
    gt = os.path.join(work, 'gt')
    os.makedirs(os.path.join(gt, 'label_02'), exist_ok=True)
    with zipfile.ZipFile(os.path.join(kitti, 'data_tracking_label_2.zip')) as z:
        lines = z.read('training/label_02/%s.txt' % sq).decode().splitlines()
    lines = [l for l in lines if int(l.split()[0]) < nframes]
    open(os.path.join(gt, 'label_02', sq + '.txt'), 'w').write('\n'.join(lines) + '\n')
    open(os.path.join(gt, 'evaluate_tracking.seqmap.training'), 'w').write(
        '%s empty 000000 %06d\n' % (sq, nframes))
    trk = os.path.join(work, 'trackers')
    for name, f in runs:
        d = os.path.join(trk, name, 'data')
        os.makedirs(d, exist_ok=True)
        r = np.loadtxt(f, ndmin=2)
        with open(os.path.join(d, sq + '.txt'), 'w') as fo:
            for row in r:
                fo.write('%d %d Car -1 -1 -10 %.2f %.2f %.2f %.2f -1 -1 -1 -1000 -1000 -1000 -10 %.6f\n'
                         % (row[0] - 1, row[1], row[2] - 1, row[3] - 1, row[4] - 1, row[5] - 1, row[6]))

    ev_cfg = trackeval.Evaluator.get_default_eval_config()
    ev_cfg.update({'PRINT_RESULTS': False, 'PRINT_CONFIG': False, 'TIME_PROGRESS': False,
                   'OUTPUT_SUMMARY': False, 'OUTPUT_DETAILED': False, 'PLOT_CURVES': False,
                   'DISPLAY_LESS_PROGRESS': True})
    ds_cfg = trackeval.datasets.Kitti2DBox.get_default_dataset_config()
    ds_cfg.update({'GT_FOLDER': gt, 'TRACKERS_FOLDER': trk, 'CLASSES_TO_EVAL': ['car'],
                   'TRACKERS_TO_EVAL': [n for n, _ in runs], 'PRINT_CONFIG': False})
    evaluator = trackeval.Evaluator(ev_cfg)
    metrics = [trackeval.metrics.CLEAR({'PRINT_CONFIG': False}),
               trackeval.metrics.Identity({'PRINT_CONFIG': False}),
               trackeval.metrics.HOTA()]
    res, _ = evaluator.evaluate([trackeval.datasets.Kitti2DBox(ds_cfg)], metrics)
    res = res['Kitti2DBox']
    hdr = '%-28s %6s %6s %6s %6s %5s %5s %5s %5s %5s %5s %5s %6s %6s' % (
        'run (seq %s, %d fr)' % (sq, nframes), 'MOTA', 'MOTP', 'Rcll', 'Prcn', 'MT', 'PT', 'ML',
        'TP', 'FP', 'IDS', 'FRAG', 'IDF1', 'HOTA')
    print(hdr)
    print('-' * len(hdr))
    for name, _ in runs:
        c = res[name][sq]['car']
        cl, idm, ho = c['CLEAR'], c['Identity'], c['HOTA']
        print('%-28s %6.2f %6.2f %6.2f %6.2f %5d %5d %5d %5d %5d %5d %5d %6.2f %6.2f' % (
            name, 100 * cl['MOTA'], 100 * cl['MOTP'], 100 * cl['CLR_Re'], 100 * cl['CLR_Pr'],
            cl['MT'], cl['PT'], cl['ML'], cl['CLR_TP'], cl['CLR_FP'], cl['IDSW'], cl['Frag'],
            100 * idm['IDF1'], 100 * np.mean(ho['HOTA'])))


if __name__ == '__main__':
    main()
