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
corrected platform. The alignment is estimated on the random2 take
and saved in alignment_results/random2_alignment_corrected.json, in the
same format as random2_alignment.json.

The correction was fitted on X in [300, 5000] mm, Y in [300, 4800] mm
and Z in [-1050, -650] mm; all RoboLoc-G trajectories lie inside that
region, and the script does not extrapolate beyond it.
"""

import argparse
import json
import logging
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pandas as pd
from data import CorrectionModel, load_correction_params
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR.parent / "tools"))
import roboloc_io as rio

logger = logging.getLogger(__name__)

CORRECTION_FILE = SCRIPT_DIR / "correction_params" / "2025-04-09_correction.json"
OFFSETS_FILE = (
    SCRIPT_DIR / "relative_position_results" / "still_relative_positions.json"
)
ALIGNMENT_FILE = SCRIPT_DIR / "alignment_results" / "random2_alignment_corrected.json"

# Take used to fit the alignment of OptiTrack with the gantry
ALIGNMENT_TAKE = "random2"

# Rigid body of the z-axis platform of the gantry, and the mobile elements that
# are at a fixed offset from it
GANTRY_BODY = "Grua"
MOBILE_ELEMENTS = ["UWB_tag", "FTM_tag", "Feet"]

SKIP_INITIAL_S = 6.0  # s, first seconds of the take not used to fit the alignment
DROPOUT_MM = 15.0  # mm, samples at this distance or more are tracking errors
MAX_TIME_OFFSET_S = 0.02  # s, largest time offset of the search

XYZ = ["X", "Y", "Z"]

FloatArray = npt.NDArray[np.float64]
BoolArray = npt.NDArray[np.bool_]

# Limits of the calibrated region: for each axis (X, Y, Z), the lowest and the
# highest position in mm
Region = dict[str, list[float]]


@dataclass
class Alignment:
    """Alignment of OptiTrack with the gantry.

    A position in OptiTrack coordinates is transformed to gantry coordinates
    with ``rotation @ position + translation``.
    """

    time_offset: float  # s, added to the time shift of OptiTrack of the dataset
    rotation: FloatArray  # 3x3 rotation matrix
    translation: FloatArray  # mm, x, y, z
    rms: float  # mm, RMS distance between OptiTrack and the gantry
    num_samples: int  # samples used to fit the alignment


def body_columns(body: str) -> list[str]:
    """Names of the X, Y, Z columns of a body in the ground-truth files."""
    return [f"{body}.{axis}" for axis in XYZ]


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


def fit_rigid_transform(
    source: FloatArray, target: FloatArray
) -> tuple[FloatArray, FloatArray]:
    """Find the rotation and the translation that best move ``source`` to ``target``.

    Both arrays have one x, y, z row per point. The result minimizes the squared
    distance between ``source @ rotation.T + translation`` and ``target``
    (Kabsch algorithm).
    """
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)

    best_rotation, _ = Rotation.align_vectors(
        target - target_center, source - source_center
    )

    rotation = best_rotation.as_matrix()
    return rotation, target_center - rotation @ source_center


def fit_alignment(ground_truth: pd.DataFrame, take: str = ALIGNMENT_TAKE) -> Alignment:
    """Fit the alignment of OptiTrack with the gantry positions of ``ground_truth``.

    The alignment is a rotation, a translation and a time offset. It is fitted
    twice: first with all the samples, and then without the tracking errors of
    OptiTrack (samples at DROPOUT_MM or more from the gantry). The first seconds
    of the take are not used.

    This is the same alignment that ``get_processed_data`` of data.py fits. There,
    all the parameters are found with a numerical minimization. Here, only the
    time offset is found that way, and the rotation and the translation of each
    time offset are computed with the Kabsch algorithm.
    """
    optitrack = rio.load_optitrack(take, GANTRY_BODY)
    time = optitrack["time"].to_numpy()
    optitrack_xyz = optitrack[XYZ].to_numpy()
    gantry_cols = body_columns(GANTRY_BODY)

    has_position = ~np.isnan(optitrack_xyz).any(axis=1)
    usable = has_position & ((time - time[0]) >= SKIP_INITIAL_S)

    def pair_positions(
        time_offset: float, samples: BoolArray
    ) -> tuple[FloatArray, FloatArray]:
        """OptiTrack positions of ``samples`` and gantry positions at the same times."""
        gantry_xyz, valid = rio.interpolate_ground_truth(
            time + time_offset, ground_truth, gantry_cols
        )
        selected = samples & valid
        return optitrack_xyz[selected], gantry_xyz[selected]

    def mse(time_offset: float, samples: BoolArray) -> float:
        """Error of the best rigid transformation for a given time offset."""
        source, target = pair_positions(time_offset, samples)
        rotation, translation = fit_rigid_transform(source, target)
        error = source @ rotation.T + translation - target
        return float(np.mean(np.sum(error**2, axis=1)))

    def fit(samples: BoolArray) -> tuple[float, FloatArray, FloatArray]:
        """Fit the time offset, the rotation and the translation with ``samples``."""
        res = minimize_scalar(
            lambda time_offset: mse(time_offset, samples),
            bounds=(-MAX_TIME_OFFSET_S, MAX_TIME_OFFSET_S),
            method="bounded",
            options={"xatol": 1e-5},
        )
        if not res.success:
            logger.warning("Minimization did not converge")
        time_offset = res.x
        source, target = pair_positions(time_offset, samples)
        rotation, translation = fit_rigid_transform(source, target)
        return time_offset, rotation, translation

    # First fit
    time_offset, rotation, translation = fit(usable)

    # Second fit discarding tracking errors of OptiTrack
    gantry_xyz, valid = rio.interpolate_ground_truth(
        time + time_offset, ground_truth, gantry_cols
    )

    distance = np.linalg.norm(
        optitrack_xyz @ rotation.T + translation - gantry_xyz, axis=1
    )

    without_tracking_errors = usable & valid & (distance < DROPOUT_MM)
    time_offset, rotation, translation = fit(without_tracking_errors)

    source, target = pair_positions(time_offset, without_tracking_errors)
    error = source @ rotation.T + translation - target
    rms = float(np.sqrt(np.mean(np.sum(error**2, axis=1))))

    return Alignment(time_offset, rotation, translation, rms, len(source))


def to_release_convention(
    rotation: FloatArray, translation: FloatArray
) -> tuple[FloatArray, tuple[float, float, float]]:
    """Convert an alignment to the parameters used in random2_alignment.json.

    The alignment of this script is x_G = R x_O + t. The released files use
    x_G = Rz(rz) Ry'(ry) Rx(rx) (x_O + shift), where Ry' is the rotation of
    coordinates_utils.coord_rotate about y, which equals the usual right-handed
    rotation by -ry.

    Returns the shift (x, y, z) in mm and the angles (rx, ry, rz) in radians.
    """
    angle_z, angle_y, angle_x = Rotation.from_matrix(rotation).as_euler("ZYX")
    return rotation.T @ translation, (angle_x, -angle_y, angle_z)


def save_alignment(alignment: Alignment) -> None:
    """Save the alignment in ALIGNMENT_FILE, in the format of random2_alignment.json."""
    shift, (rx, ry, rz) = to_release_convention(
        alignment.rotation, alignment.translation
    )
    time_shift = rio.OPTITRACK_TIME_SHIFT_S + alignment.time_offset
    data = {
        "metadata": {
            "timestamp": datetime.now().isoformat(),  # noqa: DTZ005
            "program": "generate_corrected_ground_truth.py",
            "description": "Gantry-OptiTrack alignment fitted against the CORRECTED platform "
            "positions of the random2 take (same convention as random2_alignment.json)",
        },
        "alignment_parameters": {
            "translation": {
                "x_shift_mm": float(shift[0]),
                "y_shift_mm": float(shift[1]),
                "z_shift_mm": float(shift[2]),
            },
            "rotation": {
                "x_rotation_rad": float(rx),
                "y_rotation_rad": float(ry),
                "z_rotation_rad": float(rz),
                "x_rotation_deg": float(np.degrees(rx)),
                "y_rotation_deg": float(np.degrees(ry)),
                "z_rotation_deg": float(np.degrees(rz)),
            },
            "time_shift": {"t_shift_seconds": float(time_shift)},
            "matrix_optitrack_to_gantry": {
                "R": alignment.rotation.tolist(),
                "t_mm": alignment.translation.tolist(),
            },
        },
        "results": {
            "rms_error_mm": alignment.rms,
            "input_samples_used": alignment.num_samples,
        },
    }
    ALIGNMENT_FILE.write_text(json.dumps(data, indent=2))


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("--takes", nargs="+", default=rio.TAKES)
    parser.add_argument(
        "--output-dir", type=Path, default=rio.DATA_DIR / "GROUND_TRUTH_CORRECTED"
    )
    args = parser.parse_args()

    model = load_correction_params(CORRECTION_FILE)
    region = load_calibrated_region()
    offsets = load_offsets()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    # Alignment of OptiTrack with the corrected gantry positions
    alignment = fit_alignment(
        corrected_ground_truth(ALIGNMENT_TAKE, model, region, offsets)
    )
    save_alignment(alignment)
    time_shift = rio.OPTITRACK_TIME_SHIFT_S + alignment.time_offset
    print(
        f"alignment on random2 (corrected): RMS {alignment.rms:.2f} mm "
        f"over {alignment.num_samples} samples, "
        f"clock offset {1e3 * time_shift:.2f} ms -> {ALIGNMENT_FILE.name}"
    )

    gantry_cols = body_columns(GANTRY_BODY)
    for take in args.takes:
        # Corrected ground truth in gantry coordinates
        in_gantry = corrected_ground_truth(take, model, region, offsets)
        in_gantry.to_csv(
            args.output_dir / f"{take}_ground_truth_corrected_gantry.csv", index=False
        )

        # The same in OptiTrack coordinates, with the inverse of the alignment
        in_optitrack = in_gantry.copy()

        for body in rio.BODIES:
            cols = body_columns(body)
            in_optitrack[cols] = (
                in_gantry[cols].to_numpy() - alignment.translation
            ) @ alignment.rotation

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
