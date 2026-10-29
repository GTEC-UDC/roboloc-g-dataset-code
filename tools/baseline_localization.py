"""Baseline 2D localization on RoboLoc-G with UWB and Wi-Fi FTM ranges.

Protocol (fixed before looking at the test takes):

* Split: random2 (the longest take) is the calibration take; the other six
  dynamic takes and the static take are the test takes. The only thing
  estimated on random2 is a constant range offset per anchor (mean of the
  measured minus the reference range) and, for both technologies, the standard
  deviation of the offset-corrected ranges, used as measurement noise.
* Geometry: corrected surveyed anchors by default (--anchors original for the
  original survey), independently of --gt; the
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
  position interpolated at the measurement time, over the samples inside the
  ground-truth record, pooled over the test takes: MAE, RMSE, median, P95.

Run:
    python3 tools/baseline_localization.py [--gt released|corrected]
        [--anchors original|corrected] [--json out.json]

Both versions default to corrected, as in the paper's baseline table.
"""

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import numpy.typing as npt
import pandas as pd

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))
sys.path.insert(0, str(TOOLS_DIR.parent / "gantry_optitrack_alignment"))
import roboloc_io as rio
from data import interp_columns  # pyright: ignore[reportAttributeAccessIssue]

FloatArray = npt.NDArray[np.float64]

CALIBRATION_TAKES = ["random2"]
TEST_TAKES = ["circle", "random1", "zigzag1", "zigzag2", "zigzag3", "zigzag4", "still"]

# Rigid body of the tag of each ranging technology
TAG_BODY = {"uwb": "UWB_tag", "ftm": "FTM_tag"}

# Start of both estimators: centre of the workspace (x, y), m
INITIAL_POSITION_M = (2.5, 2.5)

# LS estimator
LS_WINDOW_S = 0.5  # s, the ranges of this last time are used at each estimate
LS_MIN_ANCHORS = 3
LS_MAX_ITERATIONS = 10
LS_MIN_STEP_M = 1e-4  # m, the iteration stops when the position moves less than this

# EKF
EKF_ACCELERATION_NOISE = 0.1  # m^2/s^3, spectral density of the white acceleration
EKF_INITIAL_VARIANCE = (4.0, 4.0, 1.0, 1.0)  # m^2 (x, y) and m^2/s^2 (vx, vy)
EKF_GATE = 9.0  # largest squared innovation, in units of its variance (3 sigma)


@dataclass(frozen=True)
class Method:
    """A localization method of the comparison."""

    estimator: str  # "ls" or "ekf"
    technologies: tuple[str, ...]  # ranges that it uses: "uwb", "ftm"
    use_offsets: bool  # subtract the per-anchor offsets of the calibration take


METHODS = {
    "UWB LS (raw ranges)": Method("ls", ("uwb",), False),
    "UWB EKF (raw ranges)": Method("ekf", ("uwb",), False),
    "UWB EKF (offsets from random2)": Method("ekf", ("uwb",), True),
    "FTM EKF (raw ranges)": Method("ekf", ("ftm",), False),
    "FTM EKF (offsets from random2)": Method("ekf", ("ftm",), True),
}


def load_ranges(take: str, technology: str, gt_version: str) -> pd.DataFrame:
    """Load the ranges of a take with the ground truth at their times.

    Args:
        take (str): Name of the take.
        technology (str): "uwb" or "ftm".
        gt_version (str): Version of the ground truth, "released" or "corrected".

    Returns:
        pd.DataFrame: One row per range, with the columns of the loader of
            roboloc_io and these ones:
            - range_m: measured range, m
            - technology: "uwb" or "ftm"
            - gt_x, gt_y, gt_z: ground-truth position of the tag, m
            - gt_valid: whether the range is inside the ground-truth record
            - reference_range_m: distance from that position to the anchor, m
    """
    if technology == "uwb":
        ranges = rio.load_uwb(take)
    else:
        ranges = rio.load_ftm(take).rename(columns={"dist_m": "range_m"})

    ground_truth = rio.load_ground_truth(take, gt_version)
    tag_position_mm = interp_columns(
        ranges["time"].to_numpy(),
        ground_truth["time"].to_numpy(),
        ground_truth[rio.body_columns(TAG_BODY[technology])].to_numpy(),
    )

    ranges["technology"] = technology
    ranges["gt_x"] = tag_position_mm[:, 0] / 1000
    ranges["gt_y"] = tag_position_mm[:, 1] / 1000
    ranges["gt_z"] = tag_position_mm[:, 2] / 1000
    ranges["gt_valid"] = ~np.isnan(tag_position_mm).any(axis=1)
    ranges["reference_range_m"] = rio.reference_range(
        tag_position_mm, list(ranges["anchor"])
    )
    return ranges


def fit_range_offsets(
    technology: str, gt_version: str
) -> tuple[dict[str, float], float]:
    """Estimate the range offset of each anchor on the calibration takes.

    Args:
        technology (str): "uwb" or "ftm".
        gt_version (str): Version of the ground truth, "released" or "corrected".

    Returns:
        tuple[dict[str, float], float]: A tuple containing:
            - Offset of each anchor: mean of the measured range minus the
              reference range, m
            - Standard deviation of the ranges after subtracting the offsets, m
    """
    ranges = pd.concat(
        [load_ranges(take, technology, gt_version) for take in CALIBRATION_TAKES]
    )
    ranges = ranges[ranges["gt_valid"]]

    error = ranges["range_m"] - ranges["reference_range_m"]
    mean_error = error.groupby(ranges["anchor"]).mean()
    offsets = {str(anchor): float(offset) for anchor, offset in mean_error.items()}
    sigma = float((error - ranges["anchor"].map(offsets)).std())
    return offsets, sigma


def anchor_position_m(anchor: str) -> FloatArray:
    """Position (x, y, z) of an anchor in gantry coordinates, m."""
    return np.array(rio.ANCHORS_MM[anchor]) / 1000.0


def ls_track(ranges: pd.DataFrame, height: float) -> FloatArray:
    """Estimate the horizontal position at each range with the LS estimator.

    Each estimate is a Gauss-Newton multilateration with the latest range of
    every anchor within the last LS_WINDOW_S seconds. It starts at the previous
    estimate.

    Args:
        ranges (pd.DataFrame): Ranges ordered in time, with the columns time,
            anchor and corrected_range_m.
        height (float): Height of the tag in gantry coordinates, m.

    Returns:
        FloatArray: Estimated position (x, y) in m at each range, shape (N, 2).
            NaN where fewer than LS_MIN_ANCHORS anchors are available.
    """
    estimates = np.full((len(ranges), 2), np.nan)
    position = np.array(INITIAL_POSITION_M)
    time = ranges["time"].to_numpy()

    for i in range(len(ranges)):
        past = ranges.iloc[: i + 1]
        window = past[past["time"] >= time[i] - LS_WINDOW_S]
        latest = window.groupby("anchor").last()
        if len(latest) < LS_MIN_ANCHORS:
            continue

        anchors = np.array([anchor_position_m(anchor) for anchor in latest.index])
        measured = latest["corrected_range_m"].to_numpy()

        for _ in range(LS_MAX_ITERATIONS):
            distance = np.sqrt(
                (position[0] - anchors[:, 0]) ** 2
                + (position[1] - anchors[:, 1]) ** 2
                + (height - anchors[:, 2]) ** 2
            )
            jacobian = np.column_stack(
                [
                    (position[0] - anchors[:, 0]) / distance,
                    (position[1] - anchors[:, 1]) / distance,
                ]
            )
            step = np.linalg.lstsq(jacobian, measured - distance, rcond=None)[0]
            position = position + step
            if np.linalg.norm(step) < LS_MIN_STEP_M:
                break

        estimates[i] = position

    return estimates


def ekf_track(
    ranges: pd.DataFrame, height: float, range_sigma: dict[str, float]
) -> FloatArray:
    """Estimate the horizontal position at each range with the EKF.

    The filter has a constant-velocity model with the state (x, y, vx, vy). It
    is updated with each range as it arrives, unless the innovation is beyond
    the gate.

    Args:
        ranges (pd.DataFrame): Ranges ordered in time, with the columns time,
            anchor, technology and corrected_range_m.
        height (float): Height of the tag in gantry coordinates, m.
        range_sigma (dict[str, float]): Standard deviation of the ranges of
            each technology, m.

    Returns:
        FloatArray: Estimated position (x, y) in m at each range, shape (N, 2).
    """
    estimates = np.full((len(ranges), 2), np.nan)
    state = np.array([*INITIAL_POSITION_M, 0.0, 0.0])
    covariance = np.diag(EKF_INITIAL_VARIANCE)

    time: list[float] = ranges["time"].tolist()
    anchor_names: list[str] = ranges["anchor"].tolist()
    technologies: list[str] = ranges["technology"].tolist()
    measured: list[float] = ranges["corrected_range_m"].tolist()
    previous_time = time[0]

    for i in range(len(ranges)):
        dt = max(time[i] - previous_time, 0.0)
        previous_time = time[i]

        # Prediction
        transition = np.eye(4)
        transition[0, 2] = transition[1, 3] = dt
        axis_noise = EKF_ACCELERATION_NOISE * np.array(
            [[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]]
        )
        process_noise = np.zeros((4, 4))
        process_noise[np.ix_([0, 2], [0, 2])] = axis_noise  # x, vx
        process_noise[np.ix_([1, 3], [1, 3])] = axis_noise  # y, vy
        state = transition @ state
        covariance = transition @ covariance @ transition.T + process_noise

        # Update with the range
        anchor = anchor_position_m(anchor_names[i])
        distance = np.sqrt(
            (state[0] - anchor[0]) ** 2
            + (state[1] - anchor[1]) ** 2
            + (height - anchor[2]) ** 2
        )
        jacobian = np.array(
            [
                [
                    (state[0] - anchor[0]) / distance,
                    (state[1] - anchor[1]) / distance,
                    0.0,
                    0.0,
                ]
            ]
        )
        range_variance = range_sigma[technologies[i]] ** 2
        innovation = measured[i] - distance
        innovation_variance = (
            float((jacobian @ covariance @ jacobian.T)[0, 0]) + range_variance
        )
        if innovation**2 / innovation_variance <= EKF_GATE:
            gain = (covariance @ jacobian.T / innovation_variance).ravel()
            state = state + gain * innovation
            covariance = (np.eye(4) - np.outer(gain, jacobian)) @ covariance

        estimates[i] = state[:2]

    return estimates


def error_metrics(error: FloatArray) -> dict[str, float | int]:
    """Summary of a set of position errors in m, without the NaN ones."""
    error = error[~np.isnan(error)]
    return {
        "n": len(error),
        "mae": float(np.mean(error)),
        "rmse": float(np.sqrt(np.mean(error**2))),
        "median": float(np.median(error)),
        "p95": float(np.percentile(error, 95)),
    }


def take_errors(
    take: str,
    method: Method,
    gt_version: str,
    offsets: dict[str, float],
    range_sigma: dict[str, float],
) -> FloatArray:
    """Horizontal position errors of a method in a take.

    Args:
        take (str): Name of the take.
        method (Method): Localization method.
        gt_version (str): Version of the ground truth, "released" or "corrected".
        offsets (dict[str, float]): Range offset of each anchor, m.
        range_sigma (dict[str, float]): Standard deviation of the ranges of
            each technology, m.

    Returns:
        FloatArray: Distance in m between the estimate and the ground truth, at
            the ranges with valid ground truth.
    """
    ranges = pd.concat(
        [
            load_ranges(take, technology, gt_version)
            for technology in method.technologies
        ]
    )
    ranges = ranges.sort_values("time", kind="stable").reset_index(drop=True)

    if method.use_offsets:
        ranges["corrected_range_m"] = ranges["range_m"] - ranges["anchor"].map(offsets)
    else:
        ranges["corrected_range_m"] = ranges["range_m"]

    # The height of the tag is known: all the trajectories run at a fixed height
    height = float(np.nanmedian(ranges["gt_z"]))

    if method.estimator == "ls":
        estimates = ls_track(ranges, height)
    else:
        estimates = ekf_track(ranges, height, range_sigma)

    error = np.hypot(
        estimates[:, 0] - ranges["gt_x"].to_numpy(),
        estimates[:, 1] - ranges["gt_y"].to_numpy(),
    )
    return error[ranges["gt_valid"].to_numpy()]


def run(gt_version: str, anchor_version: str = "corrected") -> dict[str, Any]:
    """Run all the methods on the test takes.

    Args:
        gt_version (str): Version of the ground truth, "released" or "corrected".
        anchor_version (str): Fixed-sensor survey, "original" or "corrected".

    Returns:
        dict[str, Any]: The calibration (per-anchor offsets, noise and the
            split of the takes) and, for each method, the error metrics pooled
            over the test takes and of each take.
    """
    geometry = rio.configure_fixed_sensors(anchor_version)
    uwb_offsets, uwb_sigma = fit_range_offsets("uwb", gt_version)
    ftm_offsets, ftm_sigma = fit_range_offsets("ftm", gt_version)
    offsets = {**uwb_offsets, **ftm_offsets}
    range_sigma = {"uwb": uwb_sigma, "ftm": ftm_sigma}

    results: dict[str, Any] = {
        "ground_truth_version": gt_version,
        "fixed_sensor_geometry": geometry,
        "calibration": {
            "offsets_m": {"uwb": uwb_offsets, "ftm": ftm_offsets},
            "uwb_sigma_m": uwb_sigma,
            "ftm_sigma_m": ftm_sigma,
            "sigma_estimator": "pooled offset-centered random2 residuals, ddof=1",
            "n_train": {
                tech: sum(
                    int(load_ranges(take, tech, gt_version)["gt_valid"].sum())
                    for take in CALIBRATION_TAKES
                )
                for tech in ("uwb", "ftm")
            },
            "train": CALIBRATION_TAKES,
            "test": TEST_TAKES,
        },
        "methods": {},
    }

    for name, method in METHODS.items():
        errors = {
            take: take_errors(take, method, gt_version, offsets, range_sigma)
            for take in TEST_TAKES
        }
        results["methods"][name] = {
            "pooled": error_metrics(np.concatenate(list(errors.values()))),
            "per_take": {take: error_metrics(error) for take, error in errors.items()},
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

    calibration = results["calibration"]
    rounded_offsets = {
        technology: {anchor: round(offset, 3) for anchor, offset in offsets.items()}
        for technology, offsets in calibration["offsets_m"].items()
    }
    print(
        f"ground truth: {args.gt}; calibration take {calibration['train']}, "
        f"test takes {calibration['test']}"
    )
    print("per-anchor offsets (m):", rounded_offsets)
    print("fixed sensor positions:", results["fixed_sensor_geometry"]["source"])
    print(f"UWB noise after offsets (m): {calibration['uwb_sigma_m']:.9f}")
    print(f"FTM noise after offsets (m): {calibration['ftm_sigma_m']:.9f}\n")

    print(
        f"{'method':38s} {'n':>6s} {'MAE':>7s} {'RMSE':>7s} {'median':>7s} {'P95':>7s}"
        "   (m, horizontal)"
    )
    for name, result in results["methods"].items():
        pooled = result["pooled"]
        print(
            f"{name:38s} {pooled['n']:6d} {pooled['mae']:7.3f} {pooled['rmse']:7.3f} "
            f"{pooled['median']:7.3f} {pooled['p95']:7.3f}"
        )

    print("\nper take, median (m):")
    for name, result in results["methods"].items():
        medians = " ".join(
            f"{take}={metrics['median']:.2f}"
            for take, metrics in result["per_take"].items()
        )
        print(f"  {name:38s} {medians}")

    if args.json:
        args.json.write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
