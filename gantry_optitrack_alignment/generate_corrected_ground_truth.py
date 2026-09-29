#!/usr/bin/env python3
"""Generate the corrected ground truth of RoboLoc-G (offline estimate).

The released ground truth (GROUND_TRUTH/) holds the commanded gantry positions
as logged during the campaign, without correction. This script produces a
second version in which the platform position is mapped through the
position-dependent correction of the gantry,

    x' = A x + B x^2 + c,

fitted on the calibration capture of 2025-04-09 (correction_params/). x' is an
offline estimate of the position the platform actually reached; the campaign
was NOT acquired with the correction applied online. The mobile elements are
placed at their released fixed offsets from the corrected platform, as in the
paper's validation (correcting the platform first and adding the offset after,
because the correction is not linear).

Outputs, in GROUND_TRUTH_CORRECTED/ of the data directory (same columns and
timestamps as the released files):

    {take}_ground_truth_corrected_gantry.csv
    {take}_ground_truth_corrected_optitrack.csv

The OptiTrack-coordinate version needs an alignment fitted against the
corrected platform. As for the released ground truth, it is estimated on the
random2 take (rigid transformation and clock offset, first 6 s and residuals of
15 mm or more excluded) and saved in
alignment_results/random2_alignment_corrected.json, in the same format and
convention as random2_alignment.json.

The correction was fitted on X in [300, 5000] mm, Y in [300, 4800] mm and
Z in [-1050, -650] mm; all RoboLoc-G trajectories lie inside that region, and
the script refuses to extrapolate beyond it.
"""

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent / "tools"))
import roboloc_io as rio  # noqa: E402

PARAMS = SCRIPT_DIR / "correction_params" / "2025-04-09_correction.json"
OFFSETS = SCRIPT_DIR / "relative_position_results" / "still_relative_positions.json"
ALIGNMENT_OUT = SCRIPT_DIR / "alignment_results" / "random2_alignment_corrected.json"
SKIP_INITIAL_S = 6.0
DROPOUT_MM = 15.0


def load_params(path=PARAMS):
    with open(path) as f:
        p = json.load(f)
    return np.array(p["A"]), np.array(p["B"]), np.array(p["c"]), p["calibrated_region_mm"]


def correct(p, A, B, c):
    return p @ A.T + (p**2) @ B.T + c


def check_region(p, region, take):
    lo = np.array([region["X"][0], region["Y"][0], region["Z"][0]])
    hi = np.array([region["X"][1], region["Y"][1], region["Z"][1]])
    if ((p < lo) | (p > hi)).any():
        raise SystemExit(f"{take}: positions outside the calibrated region {region}; not extrapolating")


def load_offsets():
    with open(OFFSETS) as f:
        rel = json.load(f)
    return {k: np.array([v["mean_gantry_relative_position"][a] for a in "xyz"])
            for k, v in rel.items() if v.get("status") == "analyzed"}


def corrected_gantry(take, A, B, c, region, offsets):
    g = pd.read_csv(rio.DATA_DIR / "GANTRY_MEASUREMENTS" / f"{take}_gantry.csv")
    p = g[["x", "y", "z"]].to_numpy(dtype=float)
    check_region(p, region, take)
    pc = correct(p, A, B, c)
    out = pd.DataFrame({"time": g["time"].to_numpy()})
    for i, a in enumerate("XYZ"):
        out[f"Grua.{a}"] = pc[:, i]
    for body in ["UWB_tag", "FTM_tag", "Feet"]:
        for i, a in enumerate("XYZ"):
            out[f"{body}.{a}"] = pc[:, i] + offsets[body][i]
    return out


def kabsch(a, b):
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    R = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    return R, cb - R @ ca


def fit_alignment(gt, take="random2"):
    """Rigid transform and extra clock offset mapping OptiTrack Grua onto gt."""
    opt = rio.load_optitrack(take, "Grua")
    t = opt["time"].to_numpy()
    rb = opt[["X", "Y", "Z"]].to_numpy()
    cols = [f"Grua.{a}" for a in "XYZ"]
    ok0 = ~np.isnan(rb).any(axis=1) & ((t - t[0]) >= SKIP_INITIAL_S)

    def pairs(dt, mask):
        tgt, valid = rio.interpolate_ground_truth(t + dt, gt, cols)
        m = mask & valid
        return rb[m], tgt[m]

    def solve(mask):
        def cost(dt):
            a, b = pairs(dt, mask)
            R, tr = kabsch(a, b)
            return float(np.mean(np.sum((a @ R.T + tr - b) ** 2, axis=1)))
        dt = minimize_scalar(cost, bounds=(-0.02, 0.02), method="bounded", options={"xatol": 1e-5}).x
        a, b = pairs(dt, mask)
        R, tr = kabsch(a, b)
        return dt, R, tr

    dt, R, tr = solve(ok0)
    tgt, valid = rio.interpolate_ground_truth(t + dt, gt, cols)
    res = np.linalg.norm(rb @ R.T + tr - tgt, axis=1)
    clean = ok0 & valid & (res < DROPOUT_MM)
    dt, R, tr = solve(clean)
    a, b = pairs(dt, clean)
    rms = float(np.sqrt(np.mean(np.sum((a @ R.T + tr - b) ** 2, axis=1))))
    return dt, R, tr, rms, int(len(a))


def to_release_convention(R, tr):
    """x_G = R x_O + tr as the translation and angles of random2_alignment.json.

    The released files use x_G = Rz(tz) Ry'(ty) Rx(tx) (x_O + t), where Ry' is
    the rotation of coordinates_utils.coord_rotate about y, which equals the
    usual right-handed rotation by -ty.
    """
    a, b, cc = Rotation.from_matrix(R).as_euler("ZYX")
    return R.T @ tr, (cc, -b, a)


def save_alignment(dt_extra, R, tr, rms, n):
    t, (rx, ry, rz) = to_release_convention(R, tr)
    shift = rio.OPTITRACK_TIME_SHIFT_S + dt_extra
    data = {
        "metadata": {
            "timestamp": datetime.now().isoformat(),
            "program": "generate_corrected_ground_truth.py",
            "description": "Gantry-OptiTrack alignment fitted against the CORRECTED platform "
                           "positions of the random2 take (same convention as random2_alignment.json)",
        },
        "alignment_parameters": {
            "translation": {"x_shift_mm": float(t[0]), "y_shift_mm": float(t[1]), "z_shift_mm": float(t[2])},
            "rotation": {"x_rotation_rad": float(rx), "y_rotation_rad": float(ry), "z_rotation_rad": float(rz),
                         "x_rotation_deg": float(np.degrees(rx)), "y_rotation_deg": float(np.degrees(ry)),
                         "z_rotation_deg": float(np.degrees(rz))},
            "time_shift": {"t_shift_seconds": float(shift)},
            "matrix_optitrack_to_gantry": {"R": R.tolist(), "t_mm": tr.tolist()},
        },
        "results": {"rms_error_mm": rms, "input_samples_used": n},
    }
    ALIGNMENT_OUT.write_text(json.dumps(data, indent=2))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--takes", nargs="+", default=rio.TAKES)
    ap.add_argument("--output-dir", type=Path, default=rio.DATA_DIR / "GROUND_TRUTH_CORRECTED")
    args = ap.parse_args()

    A, B, c, region = load_params()
    offsets = load_offsets()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    ref = corrected_gantry("random2", A, B, c, region, offsets)
    dt, R, tr, rms, n = fit_alignment(ref)
    save_alignment(dt, R, tr, rms, n)
    print(f"alignment on random2 (corrected): RMS {rms:.2f} mm over {n} samples, "
          f"clock offset {1e3 * (rio.OPTITRACK_TIME_SHIFT_S + dt):.2f} ms -> {ALIGNMENT_OUT.name}")

    for take in args.takes:
        gtc = corrected_gantry(take, A, B, c, region, offsets)
        gtc.to_csv(args.output_dir / f"{take}_ground_truth_corrected_gantry.csv", index=False)
        opt = gtc.copy()
        for body in rio.BODIES:
            cols = [f"{body}.{a}" for a in "XYZ"]
            opt[cols] = (gtc[cols].to_numpy() - tr) @ R  # inverse of x_G = R x_O + tr
        opt.to_csv(args.output_dir / f"{take}_ground_truth_corrected_optitrack.csv", index=False)
        released = rio.load_ground_truth(take)
        d = np.linalg.norm(gtc[[f"Grua.{a}" for a in "XYZ"]].to_numpy()
                           - released[[f"Grua.{a}" for a in "XYZ"]].to_numpy(), axis=1)
        print(f"{take:8s} {len(gtc):5d} rows; |corrected - released| platform: "
              f"mean {d.mean():.2f} mm, max {d.max():.2f} mm")


if __name__ == "__main__":
    main()
