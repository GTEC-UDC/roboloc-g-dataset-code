"""Loaders and time alignment helpers for the RoboLoc-G v2 dataset.

The functions read the extracted Zenodo archives (see scripts/download_dataset.py)
and bring every stream to the time base of the ground truth:

* Ground truth (GROUND_TRUTH/, or GROUND_TRUTH_CORRECTED/): Unix time in seconds,
  positions in millimetres, 10 Hz.
* Sensor CSVs (SENSORS_MEASUREMENTS_CSV/): Unix time in nanoseconds in the
  ``timestamp`` column, already on the NTP time base of the ground truth.
* OptiTrack CSVs (OPTITRACK_MEASUREMENTS_CSV/): seconds from the capture start
  written in the file header, in the local time of the OptiTrack PC
  (Europe/Madrid), plus a constant offset of the OptiTrack clock (+17.6 ms in
  the reference take random2; the per-take estimates are in
  gantry_optitrack_alignment/alignment_results/).

``interpolate_ground_truth`` interpolates the reference at arbitrary times and
flags the samples that fall outside it or inside a gap of the gantry log (each
take has one gap of about 1 s at the onset of the first movement, where
interpolation does not follow the real motion).
"""

import json
import os
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

import numpy as np
import numpy.typing as npt
import pandas as pd

FloatArray = npt.NDArray[np.float64]
BoolArray = npt.NDArray[np.bool_]

TOOLS_DIR = Path(__file__).resolve().parent
REPO_DIR = TOOLS_DIR.parent
DATA_DIR = (
    Path(os.environ.get("ROBOLOC_G_DATA_DIR", REPO_DIR / "data" / "roboloc-g"))
    .expanduser()
    .resolve()
)
ALIGNMENT_DIR = REPO_DIR / "gantry_optitrack_alignment" / "alignment_results"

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

# Offset of the OptiTrack clock documented with the dataset (random2 take), s
OPTITRACK_TIME_SHIFT_S = 0.017593516824074437
OPTITRACK_TZ = ZoneInfo("Europe/Madrid")

# Largest interval between ground-truth samples over which interpolation is
# trusted. The gantry log is written at 10 Hz (intervals up to 0.121 s).
MAX_GT_GAP_S = 0.25

# Fixed infrastructure in gantry coordinates, millimetres (dataset description,
# table "Radio-based Sensor Infrastructure", given there in centimetres).
ANCHORS_MM = {
    "UWB_685A": (1209.2, -729.5, -848.0),
    "UWB_6867": (3082.4, -713.6, -2133.0),
    "UWB_685B": (-389.7, 3306.5, -125.0),
    "UWB_687C": (409.5, 5630.0, -125.0),
    "UWB_686F": (5552.0, 2033.6, -125.0),
    "FTM_87C6": (1961.0, -325.2, -120.0),
    "FTM_B9DC": (-392.2, 2343.2, -120.0),
    "FTM_DBF0": (3369.6, 5626.6, -120.0),
    "FTM_74E8": (5551.4, 3518.4, -120.0),
    "AOP": (2841.6, 2159.9, 439.0),
    "ISK_0": (-377.4, 2531.4, -150.0),
    "ISK_1": (5538.3, 3290.7, -145.0),
}
FLOOR_Z_MM = -2445.0  # height 0 in gantry coordinates (Z - height of the anchors)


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


def interpolate_ground_truth(
    time: npt.ArrayLike,
    ground_truth: pd.DataFrame,
    columns: list[str],
    max_gap: float = MAX_GT_GAP_S,
) -> tuple[FloatArray, BoolArray]:
    """Interpolate linearly columns of the ground truth at the given times.

    A sample is not valid if it falls outside the ground-truth record, or
    between two ground-truth samples more than ``max_gap`` seconds apart whose
    positions differ. A longer interval with the platform at rest, as in the
    static take, is kept.

    Args:
        time (ArrayLike): Times in Unix seconds, shape (N,).
        ground_truth (pd.DataFrame): Ground truth of the take.
        columns (list[str]): Columns of the ground truth to interpolate.
        max_gap (float): Largest interval between ground-truth samples that is
            interpolated across, in seconds.

    Returns:
        tuple[FloatArray, BoolArray]: A tuple containing:
            - Interpolated values, shape (N, len(columns))
            - Mask of the valid samples, shape (N,)
    """
    time = np.asarray(time, dtype=float)
    gt_time = ground_truth["time"].to_numpy()
    gt_values = ground_truth[columns].to_numpy(dtype=float)

    values = np.column_stack(
        [
            np.interp(time, gt_time, gt_values[:, i], left=np.nan, right=np.nan)
            for i in range(len(columns))
        ]
    )

    # Each time falls between the ground-truth samples next_sample - 1 and
    # next_sample
    next_sample = np.clip(
        np.searchsorted(gt_time, time, side="right"), 1, len(gt_time) - 1
    )
    interval = gt_time[next_sample] - gt_time[next_sample - 1]
    at_rest = np.all(gt_values[next_sample] == gt_values[next_sample - 1], axis=1)

    in_record = (time >= gt_time[0]) & (time <= gt_time[-1])
    has_value = ~np.isnan(values).any(axis=1)
    valid = in_record & ((interval <= max_gap) | at_rest) & has_value
    return values, valid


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


# ---------------------------------------------------------------------------
# OptiTrack
# ---------------------------------------------------------------------------


def optitrack_time_shift(take: str, per_take: bool = False) -> float:
    """Offset in seconds to add to OptiTrack times to reach the ground-truth time base.

    Args:
        take (str): Name of the take.
        per_take (bool): Use the offset estimated on the take, instead of the
            one documented with the dataset.
    """
    if not per_take:
        return OPTITRACK_TIME_SHIFT_S
    with open(ALIGNMENT_DIR / f"{take}_alignment.json") as f:
        return json.load(f)["alignment_parameters"]["time_offset"]


def optitrack_start_time(path: Path) -> float:
    """Unix time of the capture start written in the OptiTrack CSV header.

    Motive writes a 12-hour clock without AM/PM; the take name carries it.
    """
    with open(path) as f:
        items = f.readline().strip().split(",")
    metadata = dict(zip(items[::2], items[1::2]))
    am_pm = "PM" if metadata["Take Name"].strip().endswith("PM") else "AM"
    start = datetime.strptime(  # noqa: DTZ007
        f"{metadata['Capture Start Time'].strip()} {am_pm}", "%Y-%m-%d %I.%M.%S.%f %p"
    )
    return start.replace(tzinfo=OPTITRACK_TZ).timestamp()


def load_optitrack(
    take: str, body: str = "Grua", per_take_shift: bool = False
) -> pd.DataFrame:
    """Load the OptiTrack track of one rigid body, on the ground-truth time base.

    Args:
        take (str): Name of the take.
        body (str): Name of the rigid body.
        per_take_shift (bool): Use the clock offset estimated on the take,
            instead of the one documented with the dataset.

    Returns:
        pd.DataFrame: One row per frame, with the columns time (Unix seconds),
            X, Y, Z (position in OptiTrack coordinates, mm) and qX, qY, qZ, qW
            (orientation quaternion).
    """
    path = DATA_DIR / "OPTITRACK_MEASUREMENTS_CSV" / f"{take}_optitrack.csv"
    df = pd.read_csv(path, header=[1, 2, 4, 5])
    capture_time = df.iloc[:, 1].to_numpy(dtype=float)
    time_shift = optitrack_time_shift(take, per_take_shift)

    track = pd.DataFrame(
        {"time": optitrack_start_time(path) + capture_time + time_shift}
    )
    for axis in "XYZ":
        track[axis] = df[("Rigid Body", body, "Position", axis)].to_numpy()
    for axis in "XYZW":
        track[f"q{axis}"] = df[("Rigid Body", body, "Rotation", axis)].to_numpy()
    return track
