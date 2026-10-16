"""Reproduce original or corrected fixed-sensor positions from measurements."""

import argparse
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import scipy
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
DEFAULT_CORRECTION = ROOT / "gantry_optitrack_alignment/correction_params/2025-04-09_correction.json"
DEFAULT_ALIGNMENT = ROOT / "gantry_optitrack_alignment/alignment_results/random2_alignment_corrected.json"


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_heights(path):
    """Convert the measured floor/bar heights and mounting offsets from cm to mm."""
    notes = {}
    for line in path.read_text().splitlines():
        label, measurement = line.split(":", 1)
        value, unit = measurement.split()
        if unit != "cm" or label in notes:
            raise ValueError(f"Invalid height entry: {line}")
        notes[label] = float(value) * 10
    bar = notes["Support bar height above floor"]
    heights = {"AOP": notes["AOP height above floor"]}
    for sensor in ["FTM_87C6", "FTM_B9DC", "FTM_DBF0", "FTM_74E8"]:
        heights[sensor] = bar + notes["FTM offset above support bar"]
    for sensor in ["ISK_0", "ISK_1"]:
        heights[sensor] = bar + notes[f"{sensor} offset above support bar"]
    for sensor in ["UWB_685B", "UWB_687C", "UWB_686F"]:
        heights[sensor] = bar + notes["UWB offset above support bar"]
    for sensor in ["UWB_685A", "UWB_6867"]:
        heights[sensor] = notes[f"{sensor} base height above floor"]
    if not np.isfinite(list(heights.values())).all() or min(heights.values()) <= 0:
        raise ValueError("Sensor heights must be finite and positive")
    return heights


def solve(refs_mm, distances_cm, method):
    """Use the historical analytical solution, optionally refined by range fitting."""
    refs_cm = refs_mm / 10
    p1, p2, p3 = refs_cm
    d1, d2, d3 = distances_cm
    matrix = 2 * np.array([p2 - p1, p3 - p1])
    rhs = np.array([
        p2 @ p2 - p1 @ p1 + d1**2 - d2**2,
        p3 @ p3 - p1 @ p1 + d1**2 - d3**2,
    ])
    position_cm = np.linalg.solve(matrix, rhs)

    def residual(position):
        return np.linalg.norm(refs_cm - position, axis=1) - distances_cm

    if method == "least_squares":
        fit = least_squares(residual, position_cm, method="lm")
        if not fit.success:
            raise RuntimeError(fit.message)
        position_cm = fit.x
    return position_cm * 10, residual(position_cm) * 10


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version", choices=["original", "corrected"],
                        help="original: raw references + analytical; corrected: cubic references + least squares")
    parser.add_argument("--output-dir", type=Path,
                        help="Default: fixed_sensor_positions/results/<version>")
    parser.add_argument("--floor-z-mm", type=float,
                        help="Override constant floor Z in mm (default: original -2445; corrected OptiTrack origin Z)")
    parser.add_argument("--alignment", type=Path, default=DEFAULT_ALIGNMENT,
                        help="Corrected alignment JSON providing floor Z when --floor-z-mm is omitted")
    parser.add_argument("--reference-z-mm", type=float, default=-900.0,
                        help="Nominal gantry Z during reference marking (default: -900 mm)")
    parser.add_argument("--correction", type=Path, default=DEFAULT_CORRECTION,
                        help="Gantry correction JSON used by the corrected procedure")
    args = parser.parse_args()
    alignment_hash = None
    if args.floor_z_mm is not None:
        floor_z_mm = args.floor_z_mm
        floor_z_source = "explicit --floor-z-mm"
    elif args.version == "original":
        floor_z_mm = -2445.0
        floor_z_source = "historical constant floor datum"
    else:
        alignment_path = args.alignment.resolve()
        alignment_json = json.loads(alignment_path.read_text())
        translation = np.asarray(alignment_json["alignment_parameters"]["translation"], dtype=float)
        if translation.shape != (3,) or not np.isfinite(translation).all():
            raise ValueError("Alignment translation must contain three finite coordinates in mm")
        floor_z_mm = float(translation[2])
        floor_z_source = "OptiTrack origin Z from corrected alignment translation"
        alignment_hash = sha256(alignment_path)
    if not np.isfinite([floor_z_mm, args.reference_z_mm]).all():
        raise ValueError("Floor datum and marking Z must be finite")
    inputs = HERE / "inputs"
    input_hashes = {name: sha256(inputs / name) for name in [
        "reference_points.csv", "measurements.csv", "heights.txt",
    ]}
    refs = read_csv(inputs / "reference_points.csv")
    ref_ids = [row["id"].strip() for row in refs]
    if ref_ids != list("abcd"):
        raise ValueError("Reference rows must be a, b, c, d in measurement-column order")
    xy = np.array([[float(row[axis]) for axis in "xy"] for row in refs])
    xyz = np.column_stack([xy, np.full(4, args.reference_z_mm)])
    if not np.isfinite(xyz).all():
        raise ValueError("Reference coordinates must be finite")
    selected_xyz = xyz.copy()
    method = "analytical"
    correction_hash = None
    if args.version == "corrected":
        sys.path.insert(0, str(ROOT / "gantry_optitrack_alignment"))
        from data import load_correction

        correction_path = args.correction.resolve()
        correction_json = json.loads(correction_path.read_text())
        region = correction_json["calibrated_region_mm"]
        lower = np.array([region[axis][0] for axis in "XYZ"])
        upper = np.array([region[axis][1] for axis in "XYZ"])
        if ((xyz < lower) | (xyz > upper)).any():
            raise ValueError("Reference outside the calibrated region; extrapolation refused")
        correction = load_correction(correction_path)
        if correction.degree != 3:
            raise ValueError("The corrected procedure requires the adopted cubic model")
        selected_xyz = correction.apply(xyz)
        correction_hash = sha256(correction_path)
        method = "least_squares"
    heights = load_heights(inputs / "heights.txt")
    measurements = read_csv(inputs / "measurements.csv")
    if len(measurements) != len(heights) or {r["point_id"].strip() for r in measurements} != set(heights):
        raise ValueError("Expected one measurement row per sensor with a measured height")
    positions = []
    residuals = []
    for entry in measurements:
        sensor = entry["point_id"].strip()
        values = [entry[f"dist_to_ref{letter}"].strip() for letter in "ABCD"]
        indices = [i for i, value in enumerate(values) if value]
        if len(indices) != 3:
            raise ValueError(f"{sensor}: expected exactly three distances")
        distances_cm = np.array([float(values[i]) for i in indices])
        if not np.isfinite(distances_cm).all() or (distances_cm <= 0).any():
            raise ValueError(f"{sensor}: invalid distances")
        position, errors = solve(selected_xyz[indices, :2], distances_cm, method)
        positions.append({
            "sensor": sensor, "x_mm": float(position[0]), "y_mm": float(position[1]),
            "z_mm": floor_z_mm + heights[sensor],
            "height_above_floor_mm": heights[sensor],
            "references": "".join(ref_ids[i] for i in indices),
            "range_residual_rms_mm": float(np.sqrt(np.mean(errors**2))),
        })
        for i, error in zip(indices, errors):
            residuals.append({
                "sensor": sensor, "reference": ref_ids[i],
                "measured_distance_mm": float(values[i]) * 10,
                "fitted_distance_mm": float(values[i]) * 10 + float(error),
                "residual_mm": float(error),
            })
    references = [{"reference": ref_id, **{
        f"{axis}_mm": float(point[i]) for i, axis in enumerate("xyz")
    }} for ref_id, point in zip(ref_ids, selected_xyz)]
    rms_values = [row["range_residual_rms_mm"] for row in positions]
    error_values = [row["residual_mm"] for row in residuals]
    summary = {
        "version": args.version, "method": method,
        "reference_z_mm": args.reference_z_mm, "floor_z_mm": floor_z_mm,
        "floor_z_source": floor_z_source,
        "vertical_model": "constant floor Z plus measured height above floor",
        "sensor_count": len(positions), "distance_count": len(residuals),
        "mean_per_sensor_rms_mm": float(np.mean(rms_values)),
        "max_sensor_rms_mm": float(max(rms_values)),
        "global_range_rmse_mm": float(np.sqrt(np.mean(np.square(error_values)))),
        "max_abs_range_residual_mm": float(max(abs(e) for e in error_values)),
        "residual_definition": "fitted distance minus measured distance",
        "metric_interpretation": "Internal distance-fit residuals, not independently measured position errors",
        "input_sha256": input_hashes,
        "implementation_sha256": sha256(Path(__file__)),
        "correction_sha256": correction_hash,
        "alignment_sha256": alignment_hash,
        "software": {"numpy": np.__version__, "scipy": scipy.__version__},
    }
    output = args.output_dir if args.output_dir is not None else HERE / "results" / args.version
    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "positions.csv", positions)
    write_csv(output / "reference_points.csv", references)
    write_csv(output / "distance_residuals.csv", residuals)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
