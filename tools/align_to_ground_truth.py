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
from collections.abc import Callable
from dataclasses import dataclass
from functools import partial
from pathlib import Path

import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import roboloc_io as rio


@dataclass(frozen=True)
class Modality:
    """A sensor stream of the dataset."""

    body: str  # ground-truth body that the samples are referred to by default
    load: Callable[[str], pd.DataFrame]  # loads the stream of a take


MODALITIES = {
    "uwb": Modality("UWB_tag", rio.load_uwb),
    "ftm": Modality("FTM_tag", rio.load_ftm),
    "imu": Modality("UWB_tag", rio.load_imu),
    "radar_aop_scan": Modality(
        "Feet", partial(rio.load_radar, sensor="AOP", kind="radar_scan")
    ),
    "radar_isk0_scan": Modality(
        "Feet", partial(rio.load_radar, sensor="ISK0", kind="radar_scan")
    ),
    "radar_isk1_scan": Modality(
        "Feet", partial(rio.load_radar, sensor="ISK1", kind="radar_scan")
    ),
    "radar_isk0_cloud": Modality(
        "Feet", partial(rio.load_radar, sensor="ISK0", kind="cloud")
    ),
    "radar_isk1_cloud": Modality(
        "Feet", partial(rio.load_radar, sensor="ISK1", kind="cloud")
    ),
}

# Column of the measured range in the streams that have one
RANGE_COLUMN = {"uwb": "range_m", "ftm": "dist_m"}


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("modality", choices=list(MODALITIES) + ["optitrack"])
    parser.add_argument("take", choices=rio.TAKES)
    parser.add_argument(
        "--body",
        choices=rio.BODIES,
        help="ground-truth body (default depends on the modality)",
    )
    parser.add_argument(
        "--gt",
        choices=["released", "corrected"],
        default="released",
        help="ground-truth version (default: %(default)s)",
    )
    parser.add_argument(
        "--max-gap",
        type=float,
        default=rio.MAX_GT_GAP_S,
        help="largest ground-truth interval interpolated across, s "
        "(default: %(default)s)",
    )
    parser.add_argument(
        "--per-take-shift",
        action="store_true",
        help="OptiTrack only: use the per-take clock offset instead of the "
        "documented +17.6 ms",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        help="output CSV (default: <take>_<modality>_gt.csv)",
    )
    args = parser.parse_args()

    # Load the samples of the stream
    if args.modality == "optitrack":
        body = args.body or "Grua"
        samples = rio.load_optitrack(
            args.take, body, per_take_shift=args.per_take_shift
        )
    else:
        modality = MODALITIES[args.modality]
        body = args.body or modality.body
        samples = modality.load(args.take)

    # Add the ground-truth position of the body at the time of each sample
    ground_truth = rio.load_ground_truth(args.take, version=args.gt, frame="gantry")
    columns = rio.body_columns(body)
    position_mm, valid = rio.interpolate_ground_truth(
        samples["time"].to_numpy(), ground_truth, columns, args.max_gap
    )
    for i, column in enumerate(columns):
        samples[f"gt.{column}"] = position_mm[:, i]
    samples["gt_valid"] = valid

    # Add the reference range to the anchor and the ranging error
    if args.modality in RANGE_COLUMN:
        samples["ref_range_m"] = rio.reference_range(
            position_mm, list(samples["anchor"])
        )
        measured_range = samples[RANGE_COLUMN[args.modality]]
        samples["range_error_m"] = measured_range - samples["ref_range_m"]

    output = args.output or Path(f"{args.take}_{args.modality}_gt.csv")
    samples.to_csv(output, index=False)

    num_valid = int(valid.sum())
    print(
        f"{output}: {len(samples)} samples, {num_valid} with valid ground truth "
        f"({len(samples) - num_valid} outside the record or in a gap longer than "
        f"{args.max_gap} s)"
    )


if __name__ == "__main__":
    main()
