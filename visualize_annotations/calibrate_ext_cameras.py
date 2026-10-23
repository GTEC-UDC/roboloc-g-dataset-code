"""Reproduce or update the poses of the two external IEGeek cameras.

Intrinsics, distortion and image points stay fixed. World coordinates are in
metres; the radio-position and alignment sources use millimetres.
"""

import argparse
import copy
import csv
import hashlib
import json
import platform
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

import cv2
import numpy as np
import scipy
from scipy.spatial.transform import Rotation

from calibration import opencv_calibration

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parent
PACKAGE = HERE / "ext_cameras_calibration"
DEFAULT_DATA = REPOSITORY / "data/roboloc-g"
ALIGNMENT = REPOSITORY / "gantry_optitrack_alignment/alignment_results/random2_alignment_corrected.json"
RADIO = REPOSITORY / "fixed_sensor_positions/results/corrected/positions.csv"
CAMERAS = ("Nodecam1", "Nodecam2")


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_inputs():
    return {camera: json.loads((PACKAGE / "inputs" / f"{camera}.json").read_text())
            for camera in CAMERAS}


def world_points(config, version, data_dir=DEFAULT_DATA):
    """Return world points and the files used to obtain them."""
    calibration = config["calibration"]
    original = np.array(calibration["map_pos"], dtype=float)
    if version == "original":
        return original, []
    if version != "corrected":
        raise ValueError(f"Unknown calibration version: {version}")
    alignment = json.loads(ALIGNMENT.read_text())["alignment_parameters"]
    summary_path = REPOSITORY / "fixed_sensor_positions/results/corrected/summary.json"
    summary = json.loads(summary_path.read_text())
    if sha256(ALIGNMENT) != summary["alignment_sha256"]:
        raise ValueError("Radio floor datum and optical alignment do not match")
    with RADIO.open() as stream:
        radio = {row["sensor"]: row for row in csv.DictReader(stream)}
    rotation = Rotation.from_euler("xyz", alignment["rotation"])
    translation = np.array(alignment["translation"]) / 1000
    sources = [ALIGNMENT, RADIO, summary_path]
    points = []
    for point_id in calibration["point_ids"]:
        if point_id in radio:
            point = [float(radio[point_id][f"{axis}_mm"]) / 1000 for axis in "xyz"]
        elif point_id == "OptiTrack_coord_0_0_0":
            point = translation
        else:
            serial = point_id.removeprefix("Node").removeprefix("C").removeprefix("M")
            if not serial.isdecimal():
                raise ValueError(f"Unknown calibration point: {point_id}")
            source = Path(data_dir) / "OPTITRACK_CALIBRATION" / f"Node{serial}.json"
            native = np.array(json.loads(source.read_text())["position"])
            point = rotation.apply(native) + translation
            sources.append(source)
        points.append(point)
    return np.array(points), sources


def fit_pose(config, points, pixels=None, initial=None):
    """Fit only R/t using the common visualizer's calibration implementation."""
    calibration = config["calibration"]
    pixels = np.array(calibration["pixel_pos"]) if pixels is None else np.asarray(pixels)
    matrix, distortion = np.array(calibration["intr_mtx"]), np.array(calibration["dist_coeffs"])
    if initial is None:
        # Supplying both K and distortion selects solvePnP in the shared helper;
        # estimate_distortion=True does not refit these supplied coefficients.
        _, _, _, rvecs, tvecs, _, _ = opencv_calibration(
            points, pixels, (config["image"]["width"], config["image"]["height"]),
            estimate_distortion=True, intr_mtx=matrix, dist_coeffs=distortion,
        )
        rvec, tvec = rvecs[0], tvecs[0]
    else:
        success, rvec, tvec = cv2.solvePnP(
            np.asarray(points, dtype=np.float32), np.asarray(pixels, dtype=np.float32),
            matrix, distortion, np.array(initial["calibration"]["rvec"]).reshape(3, 1),
            np.array(initial["calibration"]["tvec"]).reshape(3, 1),
            useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not success:
            raise ValueError("Pose fit failed")
    rotation = cv2.Rodrigues(rvec)[0]
    output = {key: copy.deepcopy(config[key]) for key in ("IP", "name", "image")}
    output["position"] = (-rotation.T @ tvec).ravel().tolist()
    output["calibration"] = {key: copy.deepcopy(calibration[key]) for key in (
        "distortion", "map_coord_direction", "intr_mtx", "dist_coeffs")}
    output["calibration"].update({
        "rvec": rvec.ravel().tolist(), "tvec": tvec.ravel().tolist(),
        "R_t_mat": np.column_stack((rotation, tvec.ravel())).tolist(),
    })
    depths = (np.asarray(points) @ rotation.T + tvec.ravel())[:, 2]
    if not np.isfinite(depths).all() or np.min(depths) <= 0:
        raise ValueError("Non-finite pose or calibration point behind the camera")
    return output


def project_points(config, points):
    calibration = config["calibration"]
    return cv2.projectPoints(
        np.asarray(points, dtype=float), np.array(calibration["rvec"]),
        np.array(calibration["tvec"]), np.array(calibration["intr_mtx"]),
        np.array(calibration["dist_coeffs"]),
    )[0].reshape(-1, 2)


def write_archive(path, configs):
    """Write only the two consumption JSONs, with reproducible ZIP metadata."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(path, "w", compression=ZIP_DEFLATED) as archive:
        for camera in CAMERAS:
            info = ZipInfo(f"VIDEO_CAPTURES_CALIBRATION/{camera}.json", (2000, 1, 1, 0, 0, 0))
            info.compress_type = ZIP_DEFLATED
            info.external_attr = 0o100644 << 16
            archive.writestr(info, json.dumps(configs[camera], indent=2, allow_nan=False) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version", choices=("original", "corrected"))
    parser.add_argument("--data-dir", type=Path, default=DEFAULT_DATA)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--reference-zip", type=Path, help="Check original poses against the released v2 ZIP")
    parser.add_argument("--archive", type=Path, help="Write a release ZIP, separately from downloaded data")
    args = parser.parse_args()
    if args.reference_zip and args.version != "original":
        parser.error("--reference-zip is only valid for original")
    if args.archive and args.archive.resolve() == (args.data_dir / "VIDEO_CAPTURES_CALIBRATION.zip").resolve():
        parser.error("Keep the downloaded calibration ZIP; use a separate release path")
    destination = args.output_dir or PACKAGE / args.version
    destination.mkdir(parents=True, exist_ok=True)
    configs, source_paths, results = {}, {Path(__file__), HERE / "calibration.py", PACKAGE / "provenance.json"}, {}
    for camera, config in load_inputs().items():
        points, dependencies = world_points(config, args.version, args.data_dir)
        pixels = np.array(config["calibration"]["pixel_pos"])
        if points.shape != (len(pixels), 3) or len(config["calibration"]["point_ids"]) != len(pixels):
            raise ValueError(f"Mismatched correspondences: {camera}")
        output = fit_pose(config, points)
        if args.reference_zip:
            with ZipFile(args.reference_zip) as archive:
                reference = json.loads(archive.read(f"VIDEO_CAPTURES_CALIBRATION/{camera}.json"))
            for key in ("rvec", "tvec"):
                if not np.allclose(output["calibration"][key], reference["calibration"][key], rtol=0, atol=1e-7):
                    raise ValueError(f"{camera}: original {key} differs from the released pose")
            if not np.allclose(output["position"], reference["position"], rtol=0, atol=1e-8):
                raise ValueError(f"{camera}: original camera centre differs from the released pose")
            source_paths.add(args.reference_zip)
        errors = np.linalg.norm(project_points(output, points) - pixels, axis=1)
        results[camera] = {"point_ids": config["calibration"]["point_ids"], "world_points_m": points.tolist(),
                           "reprojection_errors_px": errors.tolist(),
                           "rmse_2d_px": float(np.sqrt(np.mean(errors ** 2)))}
        configs[camera] = output
        source_paths.update(dependencies)
        source_paths.add(PACKAGE / "inputs" / f"{camera}.json")
        (destination / f"{camera}.json").write_text(json.dumps(output, indent=2, allow_nan=False) + "\n")
        print(f"{camera} ({args.version}): reprojection RMSE {results[camera]['rmse_2d_px']:.4f} px")
    summary = {"version": args.version, "units": "world points and poses: m; image points: px",
               "method": "Fixed intrinsics/distortion/pixels; common OpenCV SOLVEPNP_ITERATIVE; float32 fit inputs",
               "software": {"python": platform.python_version(), "opencv": cv2.__version__, "numpy": np.__version__, "scipy": scipy.__version__},
               "source_sha256": {str(path.resolve().relative_to(REPOSITORY)) if path.resolve().is_relative_to(REPOSITORY)
                                  else path.name: sha256(path) for path in sorted(source_paths)},
               "cameras": results}
    (destination / "summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    if args.archive:
        write_archive(args.archive, configs)
        print(f"Release archive: {args.archive}")


if __name__ == "__main__":
    main()
