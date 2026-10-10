"""Alignment of the OptiTrack positions of a take with the gantry positions.

Functions shared by the scripts of this directory: fit the alignment of a take,
and save and load the alignment files of alignment_results/.
"""

import json
import logging
import os
from datetime import datetime
from pathlib import Path

import numpy as np
from data import (
    AlignmentTransform,
    CalibrationAlignmentConfig,
    CorrectionModel,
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

logger = logging.getLogger(__name__)


class AlignmentConfig(BaseModel):
    alignment: CalibrationAlignmentConfig = Field(
        default_factory=CalibrationAlignmentConfig
    )
    # Ranges of OptiTrack samples that are not used to fit the alignment
    skip_samples: SkipSamplesConfig = Field(default_factory=SkipSamplesConfig)


def align_take(
    gantry_filename: str | Path,
    optitrack_filename: str | Path,
    config: AlignmentConfig | None = None,
    correction: CorrectionModel | None = None,
) -> tuple[AlignmentTransform, float, float, int]:
    """Fit the alignment of the OptiTrack positions of a take with the gantry ones.

    The gantry positions are interpolated at the times of the OptiTrack samples,
    and the alignment (time offset, rotation and translation) is fitted with
    ``fit_alignment`` of data.py. The samples of ``config.skip_samples`` are
    not used.

    Args:
        gantry_filename (str | Path): Path to the gantry data CSV file.
        optitrack_filename (str | Path): Path to the OptiTrack data CSV file.
        config (AlignmentConfig, optional): Configuration of the alignment.
            If None an empty AlignmentConfig object is created. Defaults to None.
        correction (CorrectionModel, optional): Correction model. If given, the
            alignment is fitted against the gantry positions corrected with it.
            Defaults to None.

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

    gantry_positions = df_gantry[["x", "y", "z"]].to_numpy()
    if correction is not None:
        logger.info("Correcting the gantry positions")
        gantry_positions = correction.apply(gantry_positions)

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
        gantry_positions,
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


def save_alignment_json(
    alignment: AlignmentTransform,
    mean_distance_error: float,
    mean_square_error: float,
    sample_count: int,
    json_filename: str | Path,
    gantry_filename: str | Path,
    optitrack_filename: str | Path,
    correction_filename: str | Path | None = None,
    program: str = "run_alignment.py",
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
        correction_filename: Input file with the correction model applied to the
            gantry positions, if any
        program: Name of the program that fitted the alignment
    """
    input_files = {
        "gantry": os.path.basename(gantry_filename),
        "optitrack": os.path.basename(optitrack_filename),
    }
    if correction_filename is not None:
        input_files["correction"] = os.path.basename(correction_filename)

    alignment_data = {
        "metadata": {
            "timestamp": datetime.now().isoformat(),  # noqa: DTZ005
            "program": program,
            "description": "Gantry-OptiTrack alignment parameters",
            "input_files": input_files,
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


def load_alignment(json_filename: str | Path) -> AlignmentTransform:
    """Load the alignment of a JSON file written by ``save_alignment_json``."""
    with open(json_filename, "r") as f:
        alignment_data = json.load(f)

    return AlignmentTransform.model_validate(alignment_data["alignment_parameters"])
