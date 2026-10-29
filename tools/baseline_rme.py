"""Baseline radio-map estimation on RoboLoc-G: received power per anchor.

Task: predict the power that the mobile tag receives from each anchor at
positions not seen in training, from measurements taken elsewhere in the
workspace. Targets are the UWB received signal strength (rss column of the
UWB CSV, dBm, 1 dB steps) and the Wi-Fi FTM RSSI (mean over the frames of each
exchange, dBm).

Protocol: same split as baseline_localization.py (random2 for training, the
other six dynamic takes for testing; the static take is left out because it
holds a single position). Tag positions are the ground truth interpolated at
the measurement times (only samples inside its record). Per anchor, three predictors:

    mean:        the training mean;
    log-distance: P = P0 - 10 n log10(d), P0 and n fitted by least squares;
    k-NN:        mean of the k = 10 training samples nearest in (X, Y).

Metric: RMSE and MAE (dB) over the test samples, pooled over anchors.
Defaults: corrected tag ground truth and corrected fixed-sensor survey.
Select them independently with --gt released|corrected and --anchors original|corrected.
"""

import argparse
import json
import sys
from collections.abc import Callable
from pathlib import Path
from typing import Any

import numpy as np
import numpy.typing as npt
import pandas as pd
from scipy.spatial import cKDTree

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))
sys.path.insert(0, str(TOOLS_DIR.parent / "gantry_optitrack_alignment"))
import roboloc_io as rio
from data import interp_columns  # pyright: ignore[reportAttributeAccessIssue]

FloatArray = npt.NDArray[np.float64]

TRAIN_TAKES = ["random2"]
TEST_TAKES = ["circle", "random1", "zigzag1", "zigzag2", "zigzag3", "zigzag4"]

# Rigid body of the tag of each technology, and the column of its loader of
# roboloc_io that holds the received power
TAG_BODY = {"uwb": "UWB_tag", "ftm": "FTM_tag"}
POWER_COLUMN = {"uwb": "rss", "ftm": "rssi"}

NUM_NEIGHBORS = 10  # training samples averaged by the k-NN predictor


def load_samples(take: str, technology: str, gt_version: str) -> pd.DataFrame:
    """Load the power samples of a take with the ground truth at their times.

    Args:
        take (str): Name of the take.
        technology (str): "uwb" or "ftm".
        gt_version (str): Version of the ground truth, "released" or "corrected".

    Returns:
        pd.DataFrame: One row per sample with a power value and inside the
            ground-truth record, with the columns of the loader of roboloc_io and these ones:
            - power: received power, dBm
            - x, y: ground-truth position of the tag, mm
            - distance_m: distance from that position to the anchor, m
    """
    if technology == "uwb":
        samples = rio.load_uwb(take)
    else:
        samples = rio.load_ftm(take)
    samples = samples.rename(columns={POWER_COLUMN[technology]: "power"})

    ground_truth = rio.load_ground_truth(take, gt_version)
    tag_position_mm = interp_columns(
        samples["time"].to_numpy(),
        ground_truth["time"].to_numpy(),
        ground_truth[rio.body_columns(TAG_BODY[technology])].to_numpy(),
    )
    in_record = ~np.isnan(tag_position_mm).any(axis=1)

    samples["x"] = tag_position_mm[:, 0]
    samples["y"] = tag_position_mm[:, 1]
    samples["distance_m"] = rio.reference_range(
        tag_position_mm, list(samples["anchor"])
    )
    return samples[in_record & samples["power"].notna()]


def predict_mean(train: pd.DataFrame, test: pd.DataFrame) -> FloatArray:
    """Predict the mean power of the training samples."""
    return np.full(len(test), train["power"].mean())


def predict_log_distance(train: pd.DataFrame, test: pd.DataFrame) -> FloatArray:
    """Predict the power with the log-distance model P = P0 - 10 n log10(d).

    P0 and n are fitted to the training samples by least squares.
    """
    design = np.column_stack([np.ones(len(train)), -10 * np.log10(train["distance_m"])])
    reference_power, exponent = np.linalg.lstsq(design, train["power"], rcond=None)[0]
    prediction = reference_power - 10 * exponent * np.log10(test["distance_m"])
    return prediction


def predict_knn(train: pd.DataFrame, test: pd.DataFrame) -> FloatArray:
    """Predict the mean power of the nearest training samples in (x, y)."""
    tree = cKDTree(train[["x", "y"]].to_numpy())
    _, neighbors = tree.query(test[["x", "y"]].to_numpy(), k=NUM_NEIGHBORS)
    return train["power"].to_numpy()[neighbors].mean(axis=1)


# Each predictor takes the training and the test samples of one anchor and
# returns the predicted power of the test samples
Predictor = Callable[[pd.DataFrame, pd.DataFrame], FloatArray]
PREDICTORS: dict[str, Predictor] = {
    "mean": predict_mean,
    "log-distance": predict_log_distance,
    "k-NN": predict_knn,
}


def run(gt_version: str, anchor_version: str = "corrected") -> dict[str, Any]:
    """Evaluate the predictors of each technology on the test takes.

    Args:
        gt_version (str): Version of the ground truth, "released" or "corrected".
        anchor_version (str): Fixed-sensor survey, "original" or "corrected".

    Returns:
        dict[str, Any]: For each technology, the number of training and test
            samples, the mean over the anchors of the standard deviation of the
            test power, and the RMSE and MAE of each predictor, in dB.
    """
    results: dict[str, Any] = {
        "ground_truth_version": gt_version,
        "fixed_sensor_geometry": rio.configure_fixed_sensors(anchor_version),
    }

    for technology in ["uwb", "ftm"]:
        train = pd.concat(
            [load_samples(take, technology, gt_version) for take in TRAIN_TAKES]
        )
        test = pd.concat(
            [load_samples(take, technology, gt_version) for take in TEST_TAKES]
        )

        # Prediction errors of each predictor, one array per anchor
        errors: dict[str, list[FloatArray]] = {name: [] for name in PREDICTORS}
        for anchor, anchor_test in test.groupby("anchor"):
            anchor_train = train[train["anchor"] == anchor]
            for name, predict in PREDICTORS.items():
                prediction = predict(anchor_train, anchor_test)
                errors[name].append(anchor_test["power"].to_numpy() - prediction)

        results[technology] = {
            "n_train": len(train),
            "n_test": len(test),
            "test_std_dB": float(test.groupby("anchor")["power"].std().mean()),
        }
        for name, anchor_errors in errors.items():
            error = np.concatenate(anchor_errors)
            results[technology][name] = {
                "rmse_dB": float(np.sqrt(np.mean(error**2))),
                "mae_dB": float(np.mean(np.abs(error))),
            }

    return results


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--gt", choices=["released", "corrected"], default="corrected")
    parser.add_argument("--anchors", choices=["original", "corrected"], default="corrected")
    parser.add_argument("--json", type=Path)
    args = parser.parse_args()

    results = run(args.gt, args.anchors)

    print(f"ground truth: {args.gt}; train {TRAIN_TAKES}, test {TEST_TAKES}")
    print("fixed sensor positions:", results["fixed_sensor_geometry"]["source"])
    for technology in ("uwb", "ftm"):
        result = results[technology]
        print(
            f"\n{technology.upper()} ({result['n_train']} training, "
            f"{result['n_test']} test samples; "
            f"mean per-anchor std of the test power {result['test_std_dB']:.2f} dB)"
        )
        for name in PREDICTORS:
            metrics = result[name]
            print(
                f"  {name:13s} RMSE {metrics['rmse_dB']:5.2f} dB   "
                f"MAE {metrics['mae_dB']:5.2f} dB"
            )

    if args.json:
        args.json.write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
