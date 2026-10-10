import argparse
import json
import logging
import os
from datetime import datetime
from pathlib import Path

import numpy as np
from data import (
    AlignmentTransform,
    CalibrationAlignmentConfig,
    SkipSamplesConfig,
    fit_alignment,
    interp_columns,
    load_gantry_data,
    load_optitrack_data,
    load_optitrack_metadata,
    samples_mean_distance,
    samples_mse,
)
from pydantic import BaseModel, Field

SCRIPT_DIR = Path(__file__).resolve().parent

logger = logging.getLogger(__name__)


class AlignmentConfig(BaseModel):
    alignment: CalibrationAlignmentConfig = Field(
        default_factory=CalibrationAlignmentConfig
    )
    # Ranges of OptiTrack samples that are not used to fit the alignment
    skip_samples: SkipSamplesConfig = Field(default_factory=SkipSamplesConfig)


def save_alignment_json(
    alignment: AlignmentTransform,
    mean_distance_error: float,
    mean_square_error: float,
    sample_count: int,
    json_filename: str,
    gantry_filename: str,
    optitrack_filename: str,
) -> None:
    """Save the alignment to a JSON file with metadata.

    Args:
        alignment: Alignment of the OptiTrack positions with the gantry positions
        mean_distance_error: Mean distance between the gantry and the aligned
            OptiTrack positions, in mm
        mean_square_error: Mean squared distance between the same positions, in mm^2
        sample_count: Number of samples used to fit the alignment
        json_filename: Output JSON filename
        gantry_filename: Input gantry data filename
        optitrack_filename: Input OptiTrack data filename
    """
    alignment_data = {
        "metadata": {
            "timestamp": datetime.now().isoformat(),  # noqa: DTZ005
            "program": "run_alignment.py",
            "description": "Gantry-OptiTrack alignment parameters",
            "input_files": {
                "gantry": os.path.basename(gantry_filename),
                "optitrack": os.path.basename(optitrack_filename),
            },
        },
        "alignment_parameters": alignment.model_dump(mode="json"),
        "results": {
            "mean_distance_error": float(mean_distance_error),
            "mean_square_error": float(mean_square_error),
            "input_samples_used": int(sample_count),
        },
    }

    with open(json_filename, "w") as f:
        json.dump(alignment_data, f, indent=2, ensure_ascii=False)


def align_take(
    gantry_filename: str,
    optitrack_filename: str,
    config: AlignmentConfig | None = None,
) -> tuple[AlignmentTransform, float, float, int]:
    """Fit the alignment of the OptiTrack positions of a take with the gantry ones.

    The gantry positions are interpolated at the times of the OptiTrack samples,
    and the alignment (time offset, rotation and translation) is fitted with
    ``fit_alignment`` of data.py. The samples of ``config.skip_samples`` are
    not used.

    Args:
        gantry_filename (str): Path to the gantry data CSV file.
        optitrack_filename (str): Path to the OptiTrack data CSV file.
        config (AlignmentConfig, optional): Configuration of the alignment.
            If None an empty AlignmentConfig object is created. Defaults to None.

    Returns:
        tuple[AlignmentTransform, float, float, int]: A tuple containing:
            - Fitted alignment
            - Mean distance between the gantry and the aligned OptiTrack
              positions, in mm
            - Mean squared distance between the same positions, in mm^2
            - Number of samples used to fit the alignment
    """
    config = config or AlignmentConfig()

    # -------------------------------------------------------------------------
    # Load the Gantry and Optitrack data
    # -------------------------------------------------------------------------

    df_optitrack, num_markers = load_optitrack_data(optitrack_filename)
    metadata_optitrack = load_optitrack_metadata(optitrack_filename)

    df_gantry = load_gantry_data(gantry_filename)

    logger.info(
        f"Loaded OptiTrack data: {len(df_optitrack)} frames, {num_markers} markers"
    )
    logger.info(f"Loaded gantry data: {len(df_gantry)} frames")

    # -------------------------------------------------------------------------
    # Combine the data
    #
    # The gantry positions are interpolated at the times of the OptiTrack
    # samples, which count from the start of the capture.
    # -------------------------------------------------------------------------

    capture_start_time = metadata_optitrack["Capture Start Time"].timestamp()

    time = df_optitrack["time"].to_numpy()
    o_xyz = df_optitrack[["RB.X", "RB.Y", "RB.Z"]].to_numpy()
    g_xyz = interp_columns(
        time,
        df_gantry["time"].to_numpy() - capture_start_time,
        df_gantry[["x", "y", "z"]].to_numpy(),
    )

    # -------------------------------------------------------------------------
    # Skip samples
    #
    # This step removes hand-picked ranges of samples by setting their gantry
    # positions to NaN, which keeps them out of the alignment fit. The ranges
    # are indices of the OptiTrack samples.
    # -------------------------------------------------------------------------

    if config.skip_samples.enabled:
        for start, end in config.skip_samples.ranges:
            logger.info("Skipping samples %d to %d", start, end)
            g_xyz[start : end + 1] = np.nan

    overlap = ~np.isnan(g_xyz).any(axis=1) & ~np.isnan(o_xyz).any(axis=1)
    sample_count = int(overlap.sum())

    logger.info(f"Samples to fit: {sample_count} frames out of {len(time)} total")

    if sample_count < 10:
        raise ValueError(
            f"Insufficient data overlap: only {sample_count} frames. "
            "Check time synchronization between gantry and OptiTrack data."
        )

    # -------------------------------------------------------------------------
    # Align the OptiTrack data with the gantry data
    # -------------------------------------------------------------------------

    alignment = fit_alignment(time, g_xyz, o_xyz, config.alignment)

    o_xyz_aligned = alignment.apply(time, o_xyz)
    mean_distance_error = samples_mean_distance(g_xyz, o_xyz_aligned)
    mean_square_error = samples_mse(g_xyz, o_xyz_aligned)

    return alignment, mean_distance_error, mean_square_error, sample_count


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)

    parser = argparse.ArgumentParser(
        description="Run alignment of the Optitrack data with gantry data "
        "(time offset, rotation and translation)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )

    parser.add_argument(
        "--optitrack",
        type=str,
        required=True,
        help="Path to the CSV file with the Optitrack movement data",
    )

    parser.add_argument(
        "--gantry",
        type=str,
        required=True,
        help="Path to CSV file with the gantry movement data",
    )

    parser.add_argument(
        "--alignment-json",
        help="Path to save the alignment parameters in JSON format",
        type=str,
        default=None,
    )

    parser.add_argument(
        "--config",
        help="Path to the alignment configuration file",
        type=str,
        default=str(SCRIPT_DIR / "config.json"),
    )

    args = parser.parse_args()

    if os.path.exists(args.config):
        with open(args.config, "r") as f:
            config = AlignmentConfig.model_validate_json(f.read())
            print("Loaded alignment configuration from", args.config)
    else:
        config = AlignmentConfig()
        print("No alignment configuration file found. Using default configuration.")

    alignment, mean_distance_error, mean_square_error, sample_count = align_take(
        args.gantry,
        args.optitrack,
        config=config,
    )

    print("\n" + "=" * 60)
    print("ALIGNMENT RESULTS")
    print("=" * 60)
    print(f"Time offset [s]: {alignment.time_offset}")
    print(f"Rotation (x, y, z) [rad]: {alignment.rotation}")
    print(f"Translation (x, y, z) [mm]: {alignment.translation}")
    print(f"Mean distance error [mm]: {mean_distance_error:.6f}")
    print(f"Mean square error [mm^2]: {mean_square_error:.6f}")
    print(f"Input samples used: {sample_count}")
    print("=" * 60)

    if args.alignment_json:
        save_alignment_json(
            alignment,
            mean_distance_error,
            mean_square_error,
            sample_count,
            args.alignment_json,
            args.gantry,
            args.optitrack,
        )
        print(f"Alignment parameters saved to JSON: {args.alignment_json}")
