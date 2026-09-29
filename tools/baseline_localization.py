#!/usr/bin/env python3
"""Baseline 2D localization on RoboLoc-G with UWB and Wi-Fi FTM ranges.

Protocol (fixed before looking at the test takes):

* Split: random2 (the longest take) is the calibration take; the other six
  dynamic takes and the static take are the test takes. The only thing
  estimated on random2 is a constant range offset per anchor (mean of the
  measured minus the reference range) and, for FTM, the standard deviation
  of the offset-corrected ranges, used as measurement noise.
* Geometry: anchors at the surveyed positions of the dataset description; the
  tag height is taken as known (all trajectories run at a fixed height), so
  only X and Y are estimated.
* Estimators:
    - LS: Gauss-Newton multilateration on the latest range of every anchor
      within the last 0.5 s, at every UWB measurement (needs 3 anchors);
    - EKF: constant-velocity Kalman filter (state x, y, vx, vy), updated with
      each range as it arrives, white-acceleration process noise
      q = 0.1 m^2/s^3, 3-sigma innovation gate, started at the centre of the
      workspace with 2 m standard deviation.
* Metric: horizontal distance between the estimate and the ground-truth tag
  position interpolated at the measurement time, over the samples where the
  ground truth is valid (roboloc_io.interpolate_ground_truth), pooled over
  the test takes: MAE, RMSE, median, P95.

Run:
    python3 tools/baseline_localization.py [--gt released|corrected] [--json out.json]
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import roboloc_io as rio  # noqa: E402

TRAIN = ["random2"]
TEST = ["circle", "random1", "zigzag1", "zigzag2", "zigzag3", "zigzag4", "still"]
UWB_SIGMA = 0.15  # m, a priori UWB ranging noise
Q_ACC = 0.1  # m^2/s^3
WINDOW = 0.5  # s, LS snapshot window
GATE = 9.0  # chi-square(1) threshold, 3 sigma
TAG = {"uwb": "UWB_tag", "ftm": "FTM_tag"}


def ranges(take, tech, gt_version):
    df = rio.load_uwb(take) if tech == "uwb" else rio.load_ftm(take)
    df = df.rename(columns={"range_m": "r", "dist_m": "r"})
    gt = rio.load_ground_truth(take, gt_version)
    cols = [f"{TAG[tech]}.{a}" for a in "XYZ"]
    pos, valid = rio.interpolate_ground_truth(df["time"].to_numpy(), gt, cols)
    df["gx"], df["gy"], df["gz"] = pos[:, 0] / 1000, pos[:, 1] / 1000, pos[:, 2] / 1000
    df["valid"] = valid
    df["ref"] = rio.reference_range(pos, list(df["anchor"]))
    df["tech"] = tech
    return df


def calibrate(tech, gt_version):
    df = pd.concat([ranges(k, tech, gt_version) for k in TRAIN])
    df = df[df["valid"]]
    err = df["r"] - df["ref"]
    offsets = err.groupby(df["anchor"]).mean().to_dict()
    sigma = float((err - df["anchor"].map(offsets)).std())
    return offsets, sigma


def anchor_xyz(anchor):
    return np.array(rio.ANCHORS_MM[anchor]) / 1000.0


def ls_track(df, z):
    """Snapshot Gauss-Newton multilateration at each measurement time."""
    est = np.full((len(df), 2), np.nan)
    x = np.array([2.5, 2.5])
    t = df["time"].to_numpy()
    for i in range(len(df)):
        w = df.iloc[: i + 1]
        w = w[w["time"] >= t[i] - WINDOW].groupby("anchor").last()
        if len(w) < 3:
            continue
        A = np.array([anchor_xyz(a) for a in w.index])
        r = w["rc"].to_numpy()
        for _ in range(10):
            d = np.sqrt((x[0] - A[:, 0]) ** 2 + (x[1] - A[:, 1]) ** 2 + (z - A[:, 2]) ** 2)
            J = np.column_stack([(x[0] - A[:, 0]) / d, (x[1] - A[:, 1]) / d])
            step = np.linalg.lstsq(J, r - d, rcond=None)[0]
            x = x + step
            if np.linalg.norm(step) < 1e-4:
                break
        est[i] = x
    return est


def ekf_track(df, z, sigmas):
    """Constant-velocity EKF, one range update per measurement."""
    est = np.full((len(df), 2), np.nan)
    s = np.array([2.5, 2.5, 0.0, 0.0])
    P = np.diag([4.0, 4.0, 1.0, 1.0])
    t_prev = df["time"].iloc[0]
    for i, row in enumerate(df.itertuples()):
        dt = max(row.time - t_prev, 0.0)
        t_prev = row.time
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        Qb = Q_ACC * np.array([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]])
        Q = np.zeros((4, 4))
        Q[np.ix_([0, 2], [0, 2])] = Qb
        Q[np.ix_([1, 3], [1, 3])] = Qb
        s = F @ s
        P = F @ P @ F.T + Q
        a = anchor_xyz(row.anchor)
        d = np.sqrt((s[0] - a[0]) ** 2 + (s[1] - a[1]) ** 2 + (z - a[2]) ** 2)
        H = np.array([[(s[0] - a[0]) / d, (s[1] - a[1]) / d, 0.0, 0.0]])
        R = sigmas[row.tech] ** 2
        S = float((H @ P @ H.T)[0, 0]) + R
        innov = row.rc - d
        if innov**2 / S <= GATE:
            K = (P @ H.T / S).ravel()
            s = s + K * innov
            P = (np.eye(4) - np.outer(K, H)) @ P
        est[i] = s[:2]
    return est


def metrics(err):
    err = err[~np.isnan(err)]
    return {"n": int(len(err)), "mae": float(np.mean(err)), "rmse": float(np.sqrt(np.mean(err**2))),
            "median": float(np.median(err)), "p95": float(np.percentile(err, 95))}


def run(gt_version):
    off, sig = {}, {"uwb": UWB_SIGMA}
    off["uwb"], _ = calibrate("uwb", gt_version)
    off["ftm"], sig["ftm"] = calibrate("ftm", gt_version)
    methods = {
        "UWB LS (raw ranges)": ("ls", ["uwb"], False),
        "UWB EKF (raw ranges)": ("ekf", ["uwb"], False),
        "UWB EKF (offsets from random2)": ("ekf", ["uwb"], True),
        "FTM EKF (raw ranges)": ("ekf", ["ftm"], False),
        "FTM EKF (offsets from random2)": ("ekf", ["ftm"], True),
        "UWB+FTM EKF (offsets from random2)": ("ekf", ["uwb", "ftm"], True),
    }
    results = {"calibration": {"offsets_m": off, "ftm_sigma_m": sig["ftm"], "train": TRAIN, "test": TEST},
               "methods": {}}
    for name, (kind, techs, use_off) in methods.items():
        errs, per_take = [], {}
        for take in TEST:
            df = pd.concat([ranges(take, tech, gt_version) for tech in techs]).sort_values("time", kind="stable")
            df = df.reset_index(drop=True)
            df["rc"] = df["r"] - (df["anchor"].map({**off.get("uwb", {}), **off.get("ftm", {})}) if use_off else 0.0)
            z = float(np.nanmedian(df["gz"]))  # known, fixed tag height
            est = ls_track(df, z) if kind == "ls" else ekf_track(df, z, sig)
            e = np.hypot(est[:, 0] - df["gx"], est[:, 1] - df["gy"]).to_numpy()
            e = e[df["valid"].to_numpy()]
            errs.append(e)
            per_take[take] = metrics(e)
        results["methods"][name] = {"pooled": metrics(np.concatenate(errs)), "per_take": per_take}
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--gt", choices=["released", "corrected"], default="released")
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()
    res = run(args.gt)
    c = res["calibration"]
    print(f"ground truth: {args.gt}; calibration take {c['train']}, test takes {c['test']}")
    print("per-anchor offsets (m):", {k: {a: round(v, 3) for a, v in d.items()} for k, d in c["offsets_m"].items()})
    print(f"FTM noise after offsets (m): {c['ftm_sigma_m']:.2f}\n")
    print(f"{'method':38s} {'n':>6s} {'MAE':>7s} {'RMSE':>7s} {'median':>7s} {'P95':>7s}   (m, horizontal)")
    for name, r in res["methods"].items():
        p = r["pooled"]
        print(f"{name:38s} {p['n']:6d} {p['mae']:7.3f} {p['rmse']:7.3f} {p['median']:7.3f} {p['p95']:7.3f}")
    print("\nper take, median (m):")
    for name, r in res["methods"].items():
        print(f"  {name:38s} " + " ".join(f"{k}={v['median']:.2f}" for k, v in r["per_take"].items()))
    if args.json:
        args.json.write_text(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
