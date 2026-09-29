"""Loaders and time alignment helpers for the RoboLoc-G v2 dataset.

The functions read the extracted Zenodo archives (see scripts/download_dataset.py)
and bring every stream to the time base of the ground truth:

* Ground truth (GROUND_TRUTH/, or GROUND_TRUTH_CORRECTED/): Unix time in seconds,
  positions in millimetres, 10 Hz.
* Sensor CSVs (SENSORS_MEASUREMENTS_CSV/): Unix time in nanoseconds in the
  ``timestamp`` column, already on the NTP time base of the ground truth.
* OptiTrack CSVs (OPTITRACK_MEASUREMENTS_CSV/): seconds from the capture start
  written in the file header, in the local time of the OptiTrack PC
  (Europe/Madrid), plus a constant offset of the OptiTrack clock (+16.1 ms in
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
import pandas as pd

TOOLS_DIR = Path(__file__).resolve().parent
REPO_DIR = TOOLS_DIR.parent
DATA_DIR = Path(
    os.environ.get("ROBOLOC_G_DATA_DIR", REPO_DIR / "data" / "roboloc-g")
).expanduser().resolve()
ALIGNMENT_DIR = REPO_DIR / "gantry_optitrack_alignment" / "alignment_results"

TAKES = ["circle", "random1", "random2", "zigzag1", "zigzag2", "zigzag3", "zigzag4", "still"]
DYNAMIC_TAKES = TAKES[:-1]
BODIES = ["Grua", "UWB_tag", "FTM_tag", "Feet"]

# Offset of the OptiTrack clock documented with the dataset (random2 take), s
OPTITRACK_TIME_SHIFT_S = 0.016095560714324022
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
    b = mac.lower().split(":")
    last = (int(b[-1], 16) - 1) % 256
    return f"FTM_{b[-2].upper()}{last:02X}"


# ---------------------------------------------------------------------------
# Ground truth
# ---------------------------------------------------------------------------


def load_ground_truth(take: str, version: str = "released", frame: str = "gantry") -> pd.DataFrame:
    """Ground truth of a take.

    version: "released" (GROUND_TRUTH/, commanded gantry positions as logged) or
    "corrected" (GROUND_TRUTH_CORRECTED/, offline estimate of the position
    reached, see gantry_optitrack_alignment/generate_corrected_ground_truth.py).
    frame: "gantry" or "optitrack".
    """
    if version == "released":
        path = DATA_DIR / "GROUND_TRUTH" / f"{take}_ground_truth_{frame}.csv"
    elif version == "corrected":
        path = DATA_DIR / "GROUND_TRUTH_CORRECTED" / f"{take}_ground_truth_corrected_{frame}.csv"
    else:
        raise ValueError(f"unknown ground-truth version: {version}")
    return pd.read_csv(path)


def interpolate_ground_truth(
    t: np.ndarray,
    gt: pd.DataFrame,
    columns: list[str],
    max_gap: float = MAX_GT_GAP_S,
) -> tuple[np.ndarray, np.ndarray]:
    """Linear interpolation of ground-truth columns at times t (Unix seconds).

    Returns (values, valid). A sample is invalid if it falls outside the
    ground-truth record or between two ground-truth samples more than
    ``max_gap`` seconds apart whose positions differ (a longer interval with
    the platform at rest, as in the static take, is kept).
    """
    t = np.asarray(t, dtype=float)
    tg = gt["time"].to_numpy()
    g = gt[columns].to_numpy(dtype=float)
    values = np.column_stack(
        [np.interp(t, tg, g[:, k], left=np.nan, right=np.nan) for k in range(len(columns))]
    )
    i = np.clip(np.searchsorted(tg, t, side="right"), 1, len(tg) - 1)
    gap = tg[i] - tg[i - 1]
    still = np.all(g[i] == g[i - 1], axis=1)
    valid = (t >= tg[0]) & (t <= tg[-1]) & ((gap <= max_gap) | still) & ~np.isnan(values).any(axis=1)
    return values, valid


def reference_range(positions_mm: np.ndarray, anchor: str | list[str]) -> np.ndarray:
    """Euclidean distance in metres from positions (N x 3, mm) to anchors."""
    if isinstance(anchor, str):
        a = np.array(ANCHORS_MM[anchor])
    else:
        a = np.array([ANCHORS_MM[x] for x in anchor])
    return np.linalg.norm(np.asarray(positions_mm) - a, axis=1) / 1000.0


# ---------------------------------------------------------------------------
# Sensor streams
# ---------------------------------------------------------------------------


def _sensor_csv(take: str, *parts: str) -> Path:
    return DATA_DIR / "SENSORS_MEASUREMENTS_CSV" / parts[0] / take / parts[1]


def load_uwb(take: str) -> pd.DataFrame:
    """UWB ranges: time (s), anchor, range_m (the CSV stores millimetres), rss."""
    df = pd.read_csv(_sensor_csv(take, "UWB_FTM_IMU", "gtec-uwb-ranging-pozyx.csv"))
    return pd.DataFrame(
        {
            "time": df["timestamp"].to_numpy() / 1e9,
            "anchor": [uwb_anchor_name(a) for a in df["anchor_id"]],
            "range_m": df["range"].to_numpy() / 1000.0,
            "rss": df["rss"].to_numpy(),
            "seq": df["seq"].to_numpy(),
        }
    )


def load_ftm(take: str) -> pd.DataFrame:
    """Wi-Fi FTM: one row per ranging exchange (the CSV has one row per frame).

    Columns: time (s), anchor, dist_m (firmware estimate), rssi (mean over the
    frames of the exchange, dBm), num_frames.
    """
    df = pd.read_csv(_sensor_csv(take, "UWB_FTM_IMU", "gtec-ftm.csv"))
    g = df.groupby(["timestamp", "anchor_id"], sort=True)
    out = g.agg(dist_m=("dist_est", "first"), rssi=("frames.rssi", "mean"),
                num_frames=("num_frames", "first")).reset_index()
    out.insert(0, "time", out.pop("timestamp").to_numpy() / 1e9)
    out["anchor"] = [ftm_anchor_name(m) for m in out.pop("anchor_id")]
    return out[["time", "anchor", "dist_m", "rssi", "num_frames"]]


def load_imu(take: str) -> pd.DataFrame:
    df = pd.read_csv(_sensor_csv(take, "UWB_FTM_IMU", "gtec-uwb-imu-pozyx_0.csv"))
    df.insert(0, "time", df.pop("timestamp").to_numpy() / 1e9)
    return df


def load_radar(take: str, sensor: str, kind: str = "radar_scan") -> pd.DataFrame:
    """Radar returns ("radar_scan", all units) or points ("cloud", ISK units).

    sensor: "AOP", "ISK0" or "ISK1".
    """
    df = pd.read_csv(_sensor_csv(take, sensor, f"{kind}.csv"))
    df.insert(0, "time", df.pop("timestamp").to_numpy() / 1e9)
    return df


# ---------------------------------------------------------------------------
# OptiTrack
# ---------------------------------------------------------------------------


def optitrack_time_shift(take: str, per_take: bool = False) -> float:
    """Offset (s) to add to OptiTrack times to reach the ground-truth time base."""
    if not per_take:
        return OPTITRACK_TIME_SHIFT_S
    with open(ALIGNMENT_DIR / f"{take}_alignment.json") as f:
        return json.load(f)["alignment_parameters"]["time_shift"]["t_shift_seconds"]


def optitrack_start_time(path: Path) -> float:
    """Unix time of the capture start written in the OptiTrack CSV header.

    Motive writes a 12-hour clock without AM/PM; the take name carries it.
    """
    items = path.open().readline().strip().split(",")
    meta = dict(zip(items[::2], items[1::2]))
    ampm = "PM" if meta["Take Name"].strip().endswith("PM") else "AM"
    start = datetime.strptime(f"{meta['Capture Start Time'].strip()} {ampm}", "%Y-%m-%d %I.%M.%S.%f %p")
    return start.replace(tzinfo=OPTITRACK_TZ).timestamp()


def load_optitrack(take: str, body: str = "Grua", per_take_shift: bool = False) -> pd.DataFrame:
    """Position of one rigid body (OptiTrack coordinates, mm) on the GT time base."""
    path = DATA_DIR / "OPTITRACK_MEASUREMENTS_CSV" / f"{take}_optitrack.csv"
    df = pd.read_csv(path, header=[1, 2, 4, 5])
    t = df.iloc[:, 1].to_numpy(dtype=float)
    out = pd.DataFrame({"time": optitrack_start_time(path) + t + optitrack_time_shift(take, per_take_shift)})
    for a in "XYZ":
        out[a] = df[("Rigid Body", body, "Position", a)].to_numpy()
    for a in "XYZW":
        out[f"q{a}"] = df[("Rigid Body", body, "Rotation", a)].to_numpy()
    return out
