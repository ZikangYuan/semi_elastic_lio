#!/usr/bin/env python3
"""Score Semi-Elastic-LIO trajectories as in the paper (Table II: RMSE of ATE).

usage: evaluate.py <data> <out> <sequence> [...]
       evaluate.py --check <data> <sequence> [...]     (are the files there?)

ATE: RMSE of the position after a rigid alignment without scale. The denser of the two trajectories
is interpolated at the times of the sparser one; times inside a gap of over 1 s are not scored.
"""
import os
import sys

import numpy as np

# Table II "Ours" (= Table III "semi-elastic") in metres, sequence file, ground truth file
SEQUENCES = {
    "nclt_16": (0.92, "2013-01-10_vel.tar.gz", "groundtruth_2013-01-10.csv"),
    "utbm_2": (18.58, "utbm_2.bag", "utbm_2_gt.txt"),
    "utbm_3": (10.16, "utbm_3.bag", "utbm_3_gt.txt"),
    "urban08": (3.44, "urban08.bag", "urban08_gt.txt"),
}
LIMIT = 1.25
MIN_POSES = 0.97
MAX_GAP = 1.0


def read_truth(path):
    """Return time (s) and position (m); NCLT files are comma separated, in microseconds."""
    if not path.endswith(".csv"):
        return np.loadtxt(path, usecols=(0, 1, 2, 3))
    truth = np.genfromtxt(path, delimiter=",", usecols=(0, 1, 2, 3))
    truth = truth[np.isfinite(truth).all(axis=1)]
    truth[:, 0] /= 1e6
    return truth


def sample(track, times):
    """Interpolate a track; return the positions and which times are well inside it."""
    index = np.searchsorted(track[:, 0], times)
    good = (index > 0) & (index < len(track))
    near = np.clip(index, 1, len(track) - 1)
    good &= track[near, 0] - track[near - 1, 0] <= MAX_GAP
    return np.column_stack([np.interp(times, track[:, 0], track[:, i]) for i in (1, 2, 3)]), good


def pairs(poses, truth):
    """Return matching positions of the two trajectories."""
    begin, end = max(poses[0, 0], truth[0, 0]), min(poses[-1, 0], truth[-1, 0])
    count = [((t[:, 0] >= begin) & (t[:, 0] <= end)).sum() for t in (poses, truth)]
    if count[0] <= count[1]:
        other, good = sample(truth, poses[:, 0])
        return poses[good, 1:4], other[good]
    other, good = sample(poses, truth[:, 0])
    return other[good], truth[good, 1:4]


def errors(est, ref):
    """Return the position error of each pair after the best rigid alignment (Kabsch)."""
    est, ref = est - est.mean(axis=0), ref - ref.mean(axis=0)
    left, _, right = np.linalg.svd(est.T.dot(ref))
    flip = np.diag([1.0, 1.0, np.linalg.det(left.dot(right))])
    return est.dot(left.dot(flip).dot(right)) - ref


def rmse(error):
    """Root mean square length."""
    return float(np.sqrt((error ** 2).sum(axis=1).mean()))


def check(data, names):
    """Return whether all files of the sequences are there."""
    paths = [os.path.join(data, f) for name in names for f in SEQUENCES[name][1:]]
    missing = [path for path in paths if not os.path.exists(path)]
    for path in missing:
        print("[demo] missing: " + path)
    return not missing


def main():
    """Score each sequence and print the result."""
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    if sys.argv[1] == "--check":
        raise SystemExit(0 if check(sys.argv[2], sys.argv[3:]) else 1)
    data, out, names = sys.argv[1], sys.argv[2], sys.argv[3:]
    good = True
    for name in names:
        paper, _, truth_file = SEQUENCES[name]
        path, count = (os.path.join(out, name, f) for f in ("pose.txt", "scans.txt"))
        if not (os.path.exists(path) and os.path.exists(count)):
            print("[demo] {}: no poses, or the player did not finish".format(name))
            good = False
            continue
        poses = np.loadtxt(path, ndmin=2)
        with open(count, encoding="ascii") as text:
            scans = int(text.read())
        error = errors(*pairs(poses, read_truth(os.path.join(data, truth_file))))
        ate, share = rmse(error), len(poses) / scans
        passed = share >= MIN_POSES and ate <= LIMIT * paper
        good = good and passed
        print("[demo] {}: ATE {:.2f} m, paper {:.2f}, limit {:.2f}: {}".format(
            name, ate, paper, LIMIT * paper, "ok" if passed else "NOT MET"))
        print("[demo] {}: {} poses for {} scans ({:.1%}), {} scored, largest gap {:.2f} s; "
              "horizontal ATE {:.2f} m".format(name, len(poses), scans, share, len(error),
                                               np.diff(poses[:, 0]).max(), rmse(error[:, :2])))
    print("[demo] RESULT: {}".format("PASS" if good else "FAIL"))


if __name__ == "__main__":
    main()
