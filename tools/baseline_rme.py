#!/usr/bin/env python3
"""Baseline radio-map estimation on RoboLoc-G: received power per anchor.

Task: predict the power that the mobile tag receives from each anchor at
positions not seen in training, from measurements taken elsewhere in the
workspace. Targets are the UWB received signal strength (rss column of the
UWB CSV, dBm, 1 dB steps) and the Wi-Fi FTM RSSI (mean over the frames of each
exchange, dBm).

Protocol: same split as baseline_localization.py (random2 for training, the
other six dynamic takes for testing; the static take is left out because it
holds a single position). Tag positions are the ground truth interpolated at
the measurement times (only valid samples). Per anchor, three predictors:

    mean:        the training mean;
    log-distance: P = P0 - 10 n log10(d), P0 and n fitted by least squares;
    k-NN:        mean of the k = 10 training samples nearest in (X, Y).

Metric: RMSE and MAE (dB) over the test samples, pooled over anchors.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import roboloc_io as rio  # noqa: E402

TRAIN = ["random2"]
TEST = ["circle", "random1", "zigzag1", "zigzag2", "zigzag3", "zigzag4"]
K = 10


def samples(take, tech, gt_version):
    if tech == "uwb":
        df = rio.load_uwb(take).rename(columns={"rss": "p"})
        body = "UWB_tag"
    else:
        df = rio.load_ftm(take).rename(columns={"rssi": "p"})
        body = "FTM_tag"
    gt = rio.load_ground_truth(take, gt_version)
    pos, valid = rio.interpolate_ground_truth(df["time"].to_numpy(), gt, [f"{body}.{a}" for a in "XYZ"])
    df["x"], df["y"], df["z"] = pos[:, 0], pos[:, 1], pos[:, 2]
    df["d"] = rio.reference_range(pos, list(df["anchor"]))
    return df[valid & df["p"].notna()]


def run(gt_version):
    out = {}
    for tech in ["uwb", "ftm"]:
        tr = pd.concat([samples(k, tech, gt_version) for k in TRAIN])
        te = pd.concat([samples(k, tech, gt_version) for k in TEST])
        err = {"mean": [], "log-distance": [], "k-NN": []}
        for a, ta in te.groupby("anchor"):
            ra = tr[tr["anchor"] == a]
            err["mean"].append(ta["p"] - ra["p"].mean())
            X = np.column_stack([np.ones(len(ra)), -10 * np.log10(ra["d"])])
            coef = np.linalg.lstsq(X, ra["p"], rcond=None)[0]
            err["log-distance"].append(ta["p"] - (coef[0] - 10 * coef[1] * np.log10(ta["d"])))
            tree = cKDTree(ra[["x", "y"]].to_numpy())
            _, idx = tree.query(ta[["x", "y"]].to_numpy(), k=K)
            err["k-NN"].append(ta["p"] - ra["p"].to_numpy()[idx].mean(axis=1))
        out[tech] = {"n_train": int(len(tr)), "n_test": int(len(te)),
                     "test_std_dB": float(te.groupby("anchor")["p"].std().mean())}
        for m, e in err.items():
            e = np.concatenate([np.asarray(x) for x in e])
            out[tech][m] = {"rmse_dB": float(np.sqrt(np.mean(e**2))), "mae_dB": float(np.mean(np.abs(e)))}
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gt", choices=["released", "corrected"], default="released")
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()
    res = run(args.gt)
    print(f"ground truth: {args.gt}; train {TRAIN}, test {TEST}")
    for tech, r in res.items():
        print(f"\n{tech.upper()} ({r['n_train']} training, {r['n_test']} test samples; "
              f"mean per-anchor std of the test power {r['test_std_dB']:.2f} dB)")
        for m in ["mean", "log-distance", "k-NN"]:
            print(f"  {m:13s} RMSE {r[m]['rmse_dB']:5.2f} dB   MAE {r[m]['mae_dB']:5.2f} dB")
    if args.json:
        args.json.write_text(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
