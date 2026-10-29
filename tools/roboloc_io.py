"""Loaders and time alignment helpers for the RoboLoc-G v2 dataset.

The functions read the extracted Zenodo archives (see scripts/download_dataset.py)
and bring every stream to the time base of the ground truth:

* Ground truth (GROUND_TRUTH/, or GROUND_TRUTH_CORRECTED/): Unix time in seconds,
  positions in millimetres, 10 Hz.
* Sensor CSVs (SENSORS_MEASUREMENTS_CSV/): Unix time in nanoseconds in the
  ``timestamp`` column, already on the NTP time base of the ground truth.

The OptiTrack CSVs (OPTITRACK_MEASUREMENTS_CSV/) are loaded with data.py of
gantry_optitrack_alignment, and brought to the time base and the coordinates
of the ground truth with the alignments of its alignment_results/ directory
(see align_to_ground_truth.py).

The ground truth is interpolated at the times of the samples with
``interp_columns`` of data.py, which gives NaN outside the ground-truth record.
The record of a take in motion starts at the first sample of the gantry log,
about 1 s after the platform starts to move.
"""

import hashlib
import os
from pathlib import Path

import numpy as np
import numpy.typing as npt
import pandas as pd

FloatArray = npt.NDArray[np.float64]

TOOLS_DIR = Path(__file__).resolve().parent
REPO_DIR = TOOLS_DIR.parent
DATA_DIR = (
    Path(os.environ.get("ROBOLOC_G_DATA_DIR", REPO_DIR / "data" / "roboloc-g"))
    .expanduser()
    .resolve()
)

TAKES = [
    "circle",
    "random1",
    "random2",
    "zigzag1",
    "zigzag2",
    "zigzag3",
    "zigzag4",
    "still",
]
DYNAMIC_TAKES = TAKES[:-1]
BODIES = ["Grua", "UWB_tag", "FTM_tag", "Feet"]

SENSOR_NAMES = {
    "UWB_685A", "UWB_6867", "UWB_685B", "UWB_687C", "UWB_686F",
    "FTM_87C6", "FTM_B9DC", "FTM_DBF0", "FTM_74E8", "AOP", "ISK_0", "ISK_1",
}
ANCHORS_MM = {}
FLOOR_Z_MM = 0.0


def configure_fixed_sensors(version: str = "corrected") -> dict:
    """Select survey coordinates independently of the tag ground-truth version.

    Updates the shared geometry in place and returns its provenance. Original
    coordinates come from the full-precision survey CSV, not the rounded table.
    """
    global FLOOR_Z_MM
    if version not in ("original", "corrected"):
        raise ValueError(f"unknown fixed-sensor version: {version}")
    path = REPO_DIR / "fixed_sensor_positions/results" / version / "positions.csv"
    positions = pd.read_csv(path)
    if positions["sensor"].duplicated().any():
        raise ValueError(f"Duplicate sensor identifiers in {path}")
    if set(positions["sensor"]) != SENSOR_NAMES:
        raise ValueError(f"Fixed-sensor identifiers do not match the loader in {path}")
    xyz = positions[["x_mm", "y_mm", "z_mm"]].to_numpy(dtype=float)
    if not np.isfinite(xyz).all():
        raise ValueError(f"Nonfinite fixed-sensor coordinates in {path}")
    floor = positions["z_mm"].to_numpy() - positions["height_above_floor_mm"].to_numpy()
    if not np.isfinite(floor).all() or not np.allclose(floor, floor[0], rtol=0, atol=1e-8):
        raise ValueError(f"Inconsistent floor datum in {path}")
    mapping = {name: tuple(float(value) for value in point)
               for name, point in zip(positions["sensor"], xyz)}
    ANCHORS_MM.clear()
    ANCHORS_MM.update(mapping)
    FLOOR_Z_MM = float(floor[0])
    return {
        "version": version,
        "source": path.relative_to(REPO_DIR).as_posix(),
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "coordinate_unit": "mm",
        "floor_z_mm": FLOOR_Z_MM,
        "positions_mm": {name: list(point) for name, point in mapping.items()},
    }


configure_fixed_sensors()


def uwb_anchor_name(anchor_id: int) -> str:
    """Pozyx network id (decimal in the CSV) to the name of the description."""
    return f"UWB_{int(anchor_id):04X}"


def ftm_anchor_name(mac: str) -> str:
    """MAC reported by the tag to the anchor name of the description.

    The ESP32-S2 anchors answer from their soft-AP interface, whose MAC is the
    station MAC of the name plus one in the last byte (e.g. ...:87:c7 is
    FTM_87C6).
    """
    mac_bytes = mac.lower().split(":")
    station_last_byte = (int(mac_bytes[-1], 16) - 1) % 256
    return f"FTM_{mac_bytes[-2].upper()}{station_last_byte:02X}"


# ---------------------------------------------------------------------------
# Ground truth
# ---------------------------------------------------------------------------


def body_columns(body: str) -> list[str]:
    """Names of the X, Y, Z columns of a body in the ground-truth files."""
    return [f"{body}.{axis}" for axis in "XYZ"]


def load_ground_truth(
    take: str, version: str = "released", frame: str = "gantry"
) -> pd.DataFrame:
    """Load the ground truth of a take.

    Args:
        take (str): Name of the take.
        version (str): "released" (GROUND_TRUTH/, commanded gantry positions as
            logged) or "corrected" (GROUND_TRUTH_CORRECTED/, offline estimate of
            the position reached, see
            gantry_optitrack_alignment/generate_corrected_ground_truth.py).
        frame (str): Coordinate system of the positions, "gantry" or "optitrack".

    Returns:
        pd.DataFrame: Time in Unix seconds and the X, Y, Z position of each
            body in mm.
    """
    if version == "released":
        path = DATA_DIR / "GROUND_TRUTH" / f"{take}_ground_truth_{frame}.csv"
    elif version == "corrected":
        path = (
            DATA_DIR
            / "GROUND_TRUTH_CORRECTED"
            / f"{take}_ground_truth_corrected_{frame}.csv"
        )
    else:
        raise ValueError(f"unknown ground-truth version: {version}")
    return pd.read_csv(path)


def reference_range(positions_mm: npt.ArrayLike, anchor: str | list[str]) -> FloatArray:
    """Distance from positions to anchors.

    Args:
        positions_mm (ArrayLike): Positions in gantry coordinates, in mm, shape
            (N, 3).
        anchor (str | list[str]): Name of one anchor for all the positions, or
            the name of the anchor of each position.

    Returns:
        FloatArray: Distances in metres, shape (N,).
    """
    if isinstance(anchor, str):
        anchor_mm = np.array(ANCHORS_MM[anchor])
    else:
        anchor_mm = np.array([ANCHORS_MM[name] for name in anchor])
    return np.linalg.norm(np.asarray(positions_mm) - anchor_mm, axis=1) / 1000.0


# ---------------------------------------------------------------------------
# Sensor streams
# ---------------------------------------------------------------------------


def sensor_csv_path(take: str, sensor: str, filename: str) -> Path:
    """Path of a CSV file of a sensor in a take."""
    return DATA_DIR / "SENSORS_MEASUREMENTS_CSV" / sensor / take / filename


def load_uwb(take: str) -> pd.DataFrame:
    """Load the UWB ranges of a take.

    Returns:
        pd.DataFrame: One row per range, with the columns time (s), anchor,
            range_m (the CSV stores millimetres), rss and seq.
    """
    df = pd.read_csv(sensor_csv_path(take, "UWB_FTM_IMU", "gtec-uwb-ranging-pozyx.csv"))
    return pd.DataFrame(
        {
            "time": df["timestamp"].to_numpy() / 1e9,
            "anchor": [uwb_anchor_name(anchor_id) for anchor_id in df["anchor_id"]],
            "range_m": df["range"].to_numpy() / 1000.0,
            "rss": df["rss"].to_numpy(),
            "seq": df["seq"].to_numpy(),
        }
    )


def load_ftm(take: str) -> pd.DataFrame:
    """Load the Wi-Fi FTM ranging exchanges of a take.

    The CSV has one row per frame of each exchange.

    Returns:
        pd.DataFrame: One row per exchange, with the columns time (s), anchor,
            dist_m (firmware estimate), rssi (mean over the frames of the
            exchange, dBm) and num_frames.
    """
    frames = pd.read_csv(sensor_csv_path(take, "UWB_FTM_IMU", "gtec-ftm.csv"))
    exchanges = (
        frames.groupby(["timestamp", "anchor_id"], sort=True)
        .agg(
            dist_m=("dist_est", "first"),
            rssi=("frames.rssi", "mean"),
            num_frames=("num_frames", "first"),
        )
        .reset_index()
    )
    exchanges.insert(0, "time", exchanges.pop("timestamp").to_numpy() / 1e9)
    exchanges["anchor"] = [ftm_anchor_name(mac) for mac in exchanges.pop("anchor_id")]
    return exchanges[["time", "anchor", "dist_m", "rssi", "num_frames"]]


def load_imu(take: str) -> pd.DataFrame:
    """Load the IMU samples of a take, with the time in seconds first."""
    df = pd.read_csv(sensor_csv_path(take, "UWB_FTM_IMU", "gtec-uwb-imu-pozyx_0.csv"))
    df.insert(0, "time", df.pop("timestamp").to_numpy() / 1e9)
    return df


def load_radar(take: str, sensor: str, kind: str = "radar_scan") -> pd.DataFrame:
    """Load the data of a radar in a take, with the time in seconds first.

    Args:
        take (str): Name of the take.
        sensor (str): "AOP", "ISK0" or "ISK1".
        kind (str): "radar_scan" (returns, all the sensors) or "cloud" (points,
            ISK sensors).
    """
    df = pd.read_csv(sensor_csv_path(take, sensor, f"{kind}.csv"))
    df.insert(0, "time", df.pop("timestamp").to_numpy() / 1e9)
    return df
