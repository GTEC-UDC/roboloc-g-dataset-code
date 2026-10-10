#!/usr/bin/env python3
"""Attach the ground truth to every sample of a RoboLoc-G sensor stream.

For each sample of the chosen modality and take, the ground-truth position of
the relevant body is linearly interpolated at the sample time and written next
to it, together with a validity flag (see roboloc_io.interpolate_ground_truth).
For UWB and Wi-Fi FTM the geometric reference range to the anchor and the
ranging error are added as well.

Examples:
    python3 tools/align_to_ground_truth.py uwb circle -o circle_uwb_gt.csv
    python3 tools/align_to_ground_truth.py ftm random2 --gt corrected
    python3 tools/align_to_ground_truth.py radar_isk1_cloud zigzag1 --body Feet
    python3 tools/align_to_ground_truth.py optitrack random2 --body UWB_tag --per-take-shift

Interpolating at the sample time matters: at the 0.33 m/s of the dataset
trajectories, taking the nearest 10 Hz ground-truth sample instead can shift
the reference by up to about 17 mm.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import roboloc_io as rio  # noqa: E402

MODALITIES = {
    "uwb": ("UWB_tag", lambda take: rio.load_uwb(take)),
    "ftm": ("FTM_tag", lambda take: rio.load_ftm(take)),
    "imu": ("UWB_tag", lambda take: rio.load_imu(take)),
    "radar_aop_scan": ("Feet", lambda take: rio.load_radar(take, "AOP", "radar_scan")),
    "radar_isk0_scan": ("Feet", lambda take: rio.load_radar(take, "ISK0", "radar_scan")),
    "radar_isk1_scan": ("Feet", lambda take: rio.load_radar(take, "ISK1", "radar_scan")),
    "radar_isk0_cloud": ("Feet", lambda take: rio.load_radar(take, "ISK0", "cloud")),
    "radar_isk1_cloud": ("Feet", lambda take: rio.load_radar(take, "ISK1", "cloud")),
}


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("modality", choices=list(MODALITIES) + ["optitrack"])
    p.add_argument("take", choices=rio.TAKES)
    p.add_argument("--body", choices=rio.BODIES, help="ground-truth body (default depends on the modality)")
    p.add_argument("--gt", choices=["released", "corrected"], default="released",
                   help="ground-truth version (default: %(default)s)")
    p.add_argument("--max-gap", type=float, default=rio.MAX_GT_GAP_S,
                   help="largest ground-truth interval interpolated across, s (default: %(default)s)")
    p.add_argument("--per-take-shift", action="store_true",
                   help="OptiTrack only: use the per-take clock offset instead of the documented +17.6 ms")
    p.add_argument("-o", "--output", type=Path, help="output CSV (default: <take>_<modality>_gt.csv)")
    args = p.parse_args()

    if args.modality == "optitrack":
        body = args.body or "Grua"
        df = rio.load_optitrack(args.take, body, per_take_shift=args.per_take_shift)
    else:
        default_body, loader = MODALITIES[args.modality]
        body = args.body or default_body
        df = loader(args.take)

    gt = rio.load_ground_truth(args.take, version=args.gt, frame="gantry")
    cols = [f"{body}.{a}" for a in "XYZ"]
    pos, valid = rio.interpolate_ground_truth(df["time"].to_numpy(), gt, cols, args.max_gap)
    for i, c in enumerate(cols):
        df[f"gt.{c}"] = pos[:, i]
    df["gt_valid"] = valid

    if args.modality in ("uwb", "ftm"):
        df["ref_range_m"] = rio.reference_range(pos, list(df["anchor"]))
        meas = "range_m" if args.modality == "uwb" else "dist_m"
        df["range_error_m"] = df[meas] - df["ref_range_m"]

    out = args.output or Path(f"{args.take}_{args.modality}_gt.csv")
    df.to_csv(out, index=False)
    n = len(df)
    print(f"{out}: {n} samples, {int(valid.sum())} with valid ground truth "
          f"({n - int(valid.sum())} outside the record or in a gap longer than {args.max_gap} s)")


if __name__ == "__main__":
    main()
