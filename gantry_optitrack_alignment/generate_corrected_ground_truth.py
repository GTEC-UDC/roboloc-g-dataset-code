"""Generate the corrected ground truth of RoboLoc-G (offline estimate).

The released ground truth (GROUND_TRUTH/) holds the raw commanded gantry
positions logged during the campaign, without correction. This script
produces a new version in which the platform position is mapped through
the position-dependent correction of the gantry,

    x' = c + A_1 x + A_2 x^2 + ... + A_n x^n,

where x is the raw position vector, and x' is the corrected position
vector. The powers are taken element by element. Its parameters were
fitted on the calibration capture of 2025-04-09 (correction_params/).
The mobile elements are placed at their released fixed offsets from the
corrected z-axis platform.

The script writes in GROUND_TRUTH_CORRECTED/ these files:

    {take}_ground_truth_corrected_gantry.csv
    {take}_ground_truth_corrected_optitrack.csv

The OptiTrack-coordinate version needs an alignment fitted against the
corrected platform. The alignment is fitted on the random2 take, with
the same function and configuration as run_alignment.py, and saved in
alignment_results/random2_alignment_corrected.json.

The correction was fitted on X in [300, 5000] mm, Y in [300, 4800] mm
and Z in [-1050, -650] mm; all RoboLoc-G trajectories lie inside that
region, and the script does not extrapolate beyond it.
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pandas as pd
from alignment import AlignmentConfig, align_take, save_alignment_json
from data import CorrectionModel, load_correction
from scipy.spatial.transform import Rotation

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent / "tools"))
import roboloc_io as rio

CORRECTION_FILE = SCRIPT_DIR / "correction_params" / "2025-04-09_correction.json"
OFFSETS_FILE = (
    SCRIPT_DIR / "relative_position_results" / "still_relative_positions.json"
)
ALIGNMENT_FILE = SCRIPT_DIR / "alignment_results" / "random2_alignment_corrected.json"
ALIGNMENT_CONFIG_FILE = SCRIPT_DIR / "config.json"

# Take used to fit the alignment of OptiTrack with the gantry
ALIGNMENT_TAKE = "random2"

# Rigid body of the z-axis platform of the gantry, and the mobile elements that
# are at a fixed offset from it
GANTRY_BODY = "Grua"
MOBILE_ELEMENTS = ["UWB_tag", "FTM_tag", "Feet"]

XYZ = ["X", "Y", "Z"]

FloatArray = npt.NDArray[np.float64]

# Limits of the calibrated region: for each axis (X, Y, Z), the lowest and the
# highest position in mm
Region = dict[str, list[float]]


def load_calibrated_region(path: Path = CORRECTION_FILE) -> Region:
    """Load the region where the correction model was fitted."""
    with open(path) as f:
        return json.load(f)["calibrated_region_mm"]


def check_calibrated_region(positions: FloatArray, region: Region, take: str) -> None:
    """Stop the script if any position is outside the calibrated region."""
    lower = np.array([region[axis][0] for axis in XYZ])
    upper = np.array([region[axis][1] for axis in XYZ])
    if ((positions < lower) | (positions > upper)).any():
        raise ValueError(
            f"{take}: positions outside the calibrated region {region}; "
            "not extrapolating"
        )


def load_offsets() -> dict[str, FloatArray]:
    """Load the offset of each mobile element from the gantry position.

    Returns the offset of each element in gantry coordinates (x, y, z), in mm.
    """
    with open(OFFSETS_FILE) as f:
        relative_positions = json.load(f)
    return {
        body: np.array([result["mean_gantry_relative_position"][a] for a in "xyz"])
        for body, result in relative_positions.items()
        if result.get("status") == "analyzed"
    }


def corrected_ground_truth(
    take: str, model: CorrectionModel, region: Region, offsets: dict[str, FloatArray]
) -> pd.DataFrame:
    """Compute the corrected ground truth of a take, in gantry coordinates.

    The gantry positions are corrected with ``model``. Each mobile element is
    placed at its offset from the corrected gantry position.
    """
    gantry = pd.read_csv(rio.DATA_DIR / "GANTRY_MEASUREMENTS" / f"{take}_gantry.csv")
    positions = gantry[["x", "y", "z"]].to_numpy(dtype=float)
    check_calibrated_region(positions, region, take)
    corrected = model.apply(positions)

    ground_truth = pd.DataFrame({"time": gantry["time"].to_numpy()})

    for i, axis in enumerate(XYZ):
        ground_truth[f"{GANTRY_BODY}.{axis}"] = corrected[:, i]

    for body in MOBILE_ELEMENTS:
        for i, axis in enumerate(XYZ):
            ground_truth[f"{body}.{axis}"] = corrected[:, i] + offsets[body][i]

    return ground_truth


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--takes", nargs="+", default=rio.TAKES)
    parser.add_argument(
        "--output-dir", type=Path, default=rio.DATA_DIR / "GROUND_TRUTH_CORRECTED"
    )
    args = parser.parse_args()

    model = load_correction(CORRECTION_FILE)
    region = load_calibrated_region()
    offsets = load_offsets()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    # Align the OptiTrack data with the corrected gantry positions
    gantry_file = rio.DATA_DIR / "GANTRY_MEASUREMENTS" / f"{ALIGNMENT_TAKE}_gantry.csv"
    optitrack_file = (
        rio.DATA_DIR / "OPTITRACK_MEASUREMENTS_CSV" / f"{ALIGNMENT_TAKE}_optitrack.csv"
    )

    gantry_positions = pd.read_csv(gantry_file)[["x", "y", "z"]].to_numpy(dtype=float)
    check_calibrated_region(gantry_positions, region, ALIGNMENT_TAKE)

    config = AlignmentConfig.model_validate_json(ALIGNMENT_CONFIG_FILE.read_text())
    config.alignment.minimize_options.display = False

    alignment, mean_distance_error, mean_square_error, sample_count = align_take(
        gantry_file, optitrack_file, config, correction=model
    )

    save_alignment_json(
        alignment,
        mean_distance_error,
        mean_square_error,
        sample_count,
        ALIGNMENT_FILE,
        gantry_file,
        optitrack_file,
        correction_filename=CORRECTION_FILE,
        program="generate_corrected_ground_truth.py",
    )

    print(
        f"alignment on {ALIGNMENT_TAKE} (corrected): "
        f"RMS {np.sqrt(mean_square_error):.2f} mm over {sample_count} samples, "
        f"clock offset {1e3 * alignment.time_offset:.2f} ms -> {ALIGNMENT_FILE.name}"
    )

    rotation = Rotation.from_euler("xyz", alignment.rotation)
    translation = np.asarray(alignment.translation)

    gantry_cols = rio.body_columns(GANTRY_BODY)
    for take in args.takes:
        # Corrected ground truth in gantry coordinates
        in_gantry = corrected_ground_truth(take, model, region, offsets)
        in_gantry.to_csv(
            args.output_dir / f"{take}_ground_truth_corrected_gantry.csv", index=False
        )

        # The same in OptiTrack coordinates, with the inverse of the alignment
        in_optitrack = in_gantry.copy()

        for body in rio.BODIES:
            cols = rio.body_columns(body)
            in_optitrack[cols] = rotation.apply(
                in_gantry[cols].to_numpy() - translation, inverse=True
            )

        in_optitrack.to_csv(
            args.output_dir / f"{take}_ground_truth_corrected_optitrack.csv",
            index=False,
        )

        # Distance between the corrected and the released gantry positions
        released = rio.load_ground_truth(take)
        distance = np.linalg.norm(
            in_gantry[gantry_cols].to_numpy() - released[gantry_cols].to_numpy(),
            axis=1,
        )
        print(
            f"{take:8s} {len(in_gantry):5d} rows; |corrected - released| platform: "
            f"mean {distance.mean():.2f} mm, max {distance.max():.2f} mm"
        )


if __name__ == "__main__":
    main()
