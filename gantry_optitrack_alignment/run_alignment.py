import argparse
import json
import logging
import os
import sys
from datetime import datetime
from pathlib import Path

from data import load_bad_frames, load_gantry_data, load_optitrack_data, load_optitrack_metadata
from coordinates_utils import (
    TransformRotateCenter,
    TransformRotate,
    TransformShiftT,
    TransformShiftXYZ,
    coord_transform,
    coord_mse,
)
import numpy as np
import scipy as scp

SCRIPT_DIR = Path(__file__).resolve().parent


def save_alignment_json(alignment_params: np.ndarray, final_error: float, 
                       sample_count: int, json_filename: str, gantry_filename: str, 
                       optitrack_filename: str) -> None:
    """Save alignment parameters to JSON file with full precision and metadata.
    
    Args:
        alignment_params: Array of 7 alignment parameters
        final_error: Final alignment MSE error
        sample_count: Number of input samples used for optimization
        json_filename: Output JSON filename
        gantry_filename: Input gantry data filename
        optitrack_filename: Input OptiTrack data filename
    """
    alignment_data = {
        "metadata": {
            "timestamp": datetime.now().isoformat(),
            "program": "run_alignment.py",
            "description": "Gantry-OptiTrack alignment parameters (translation and rotation only)",
            "input_files": {
                "gantry": gantry_filename,
                "optitrack": optitrack_filename
            }
        },
        "alignment_parameters": {
            "translation": {
                "x_shift_mm": float(alignment_params[0]),
                "y_shift_mm": float(alignment_params[1]),
                "z_shift_mm": float(alignment_params[2])
            },
            "rotation": {
                "x_rotation_rad": float(alignment_params[3]),
                "y_rotation_rad": float(alignment_params[4]),
                "z_rotation_rad": float(alignment_params[5]),
                "x_rotation_deg": float(np.degrees(alignment_params[3])),
                "y_rotation_deg": float(np.degrees(alignment_params[4])),
                "z_rotation_deg": float(np.degrees(alignment_params[5]))
            },
            "time_shift": {
                "t_shift_seconds": float(alignment_params[6])
            }
        },
        "results": {
            "final_mse_error": float(final_error),
            "parameter_count": 7,
            "input_samples_used": int(sample_count),
            "raw_parameters_array": alignment_params.tolist()
        }
    }
    
    with open(json_filename, 'w') as f:
        json.dump(alignment_data, f, indent=2, ensure_ascii=False)


def validate_alignment_params(params: list[float]) -> tuple[bool, str]:
    """Validate alignment parameters to prevent optimization issues.
    
    Args:
        params: List of 7 alignment parameters [x, y, z, rot_x, rot_y, rot_z, t_shift]
        
    Returns:
        Tuple of (is_valid, error_message)
    """
    if len(params) != 7:
        return False, f"Expected 7 parameters, got {len(params)}"
    
    # Check for NaN or infinite values
    if any(np.isnan(p) or np.isinf(p) for p in params):
        return False, "Parameters contain NaN or infinite values"
    
    # Check translation parameters (reasonable range: -10000 to 10000 mm)
    for i, coord in enumerate(['x', 'y', 'z']):
        if abs(params[i]) > 10000:
            return False, f"Translation {coord} ({params[i]}) exceeds reasonable range (±10000 mm)"
    
    # Check rotation parameters (reasonable range: -π to π radians)
    for i, axis in enumerate(['x', 'y', 'z'], start=3):
        if abs(params[i]) > np.pi:
            return False, f"Rotation {axis} ({params[i]} rad = {np.degrees(params[i]):.1f}°) exceeds reasonable range (±180°)"
    
    # Check time shift (reasonable range: -3600 to 3600 seconds)
    if abs(params[6]) > 3600:
        return False, f"Time shift ({params[6]} s) exceeds reasonable range (±3600 s)"
    
    return True, ""


def get_aligned_data(
    gantry_filename: str,
    optitrack_filename: str,
    bad_frames: list[tuple[int, int]] = None,
    alignment_init_params: list[float] = None,
    fix_time_shift: float = None,
    max_rotation_deg: float = None,
) -> tuple[np.ndarray, float, int]:
    """Process and align gantry and OptiTrack data.

    This function loads gantry and OptiTrack data, aligns them temporally and spatially,
    and handles bad frames. It performs only alignment (translation, rotation, and time shift)
    without the more complex calibration transformations.

    Args:
        gantry_filename (str): Path to the gantry data CSV file.
        optitrack_filename (str): Path to the OptiTrack data CSV file.
        bad_frames (list[tuple[int, int]], optional): List of frame ranges to
            exclude. Defaults to None.
        alignment_init_params (list[float], optional): Initial alignment
            parameters [x_shift, y_shift, z_shift, rot_x, rot_y, rot_z, t_shift].
            Defaults to None.
        fix_time_shift (float, optional): Fix time shift to this value (seconds).
            If None, time shift will be optimized. Defaults to None.
        max_rotation_deg (float, optional): Maximum allowed rotation in degrees.
            If None, uses default bounds. Defaults to None.

    Returns:
        tuple[np.ndarray, float, int]: A tuple containing:
            - Array of alignment parameters [x_shift, y_shift, z_shift, rot_x, rot_y, rot_z, t_shift]
            - Final alignment error (MSE)
            - Number of input samples used for optimization
    """
    # -------------------------------------------------------------------------
    # Load the Gantry and Optitrack data
    # -------------------------------------------------------------------------

    df_optitrack, num_markers = load_optitrack_data(optitrack_filename)
    metadata_optitrack = load_optitrack_metadata(optitrack_filename)

    df_gantry = load_gantry_data(gantry_filename)

    # -------------------------------------------------------------------------
    # Validate input data
    # -------------------------------------------------------------------------
    
    logger.info(f"Loaded OptiTrack data: {len(df_optitrack)} frames, {num_markers} markers")
    logger.info(f"Loaded gantry data: {len(df_gantry)} frames")
    
    # Check for sufficient data overlap
    t_o_min, t_o_max = df_optitrack["time"].min(), df_optitrack["time"].max()
    t_g_min, t_g_max = df_gantry["time"].min(), df_gantry["time"].max()
    
    logger.info(f"OptiTrack time range: {t_o_min:.3f} to {t_o_max:.3f} s")
    logger.info(f"Gantry time range: {t_g_min:.3f} to {t_g_max:.3f} s")

    # -------------------------------------------------------------------------
    # Combine the data
    # -------------------------------------------------------------------------

    capture_start_time = metadata_optitrack["Capture Start Time"].timestamp()

    df = df_optitrack.copy()
    t_o = df_optitrack["time"]
    t_g = df_gantry["time"] - capture_start_time

    df["GAN.X"] = np.interp(t_o, t_g, df_gantry["x"], left=np.nan, right=np.nan)
    df["GAN.Y"] = np.interp(t_o, t_g, df_gantry["y"], left=np.nan, right=np.nan)
    df["GAN.Z"] = np.interp(t_o, t_g, df_gantry["z"], left=np.nan, right=np.nan)

    # Check for data overlap after time adjustment
    valid_gantry_data = ~(df["GAN.X"].isna() | df["GAN.Y"].isna() | df["GAN.Z"].isna())
    valid_optitrack_data = ~(df["RB.X"].isna() | df["RB.Y"].isna() | df["RB.Z"].isna())
    overlapping_data = valid_gantry_data & valid_optitrack_data
    
    logger.info(f"Data overlap: {overlapping_data.sum()} frames out of {len(df)} total")
    
    # Store the sample count used for optimization
    optimization_sample_count = overlapping_data.sum()
    
    if optimization_sample_count < 10:
        raise ValueError(f"Insufficient data overlap: only {optimization_sample_count} frames. "
                        "Check time synchronization between gantry and OptiTrack data.")

    # -------------------------------------------------------------------------
    # Align the optitrack data with the gantry data
    #
    # The optitrack data is rotated and translated to align it with the gantry
    # data. 
    
    # Determine if we're optimizing time shift or fixing it
    optimize_time_shift = fix_time_shift is None
    
    # Function to transform the data based on an array of parameters
    def coord_transform_array(x, df):
        try:
            # If time shift is fixed, use the fixed value; otherwise use optimized value
            if optimize_time_shift:
                time_shift_value = x[6] if len(x) > 6 else 0.0
            else:
                time_shift_value = fix_time_shift
            
            result = coord_transform(
                df,
                [
                    TransformShiftXYZ(x[0], x[1], x[2]),
                    TransformRotate("x", x[3]),
                    TransformRotate("y", x[4]),
                    TransformRotate("z", x[5]),
                    TransformShiftT(time_shift_value),
                ],
            )
            return result
        except Exception as e:
            logger.warning(f"Error in coordinate transformation: {e}")
            # Return original dataframe to prevent crash
            return df

    # Gantry data
    df_gantry_tr = df[["time", "GAN.X", "GAN.Y", "GAN.Z"]]
    df_gantry_tr.columns = ["time", "x", "y", "z"]

    # Optitrack data
    df_optitrack_tr = df[["time", "RB.X", "RB.Y", "RB.Z"]]
    df_optitrack_tr.columns = ["time", "x", "y", "z"]

    # Initial alignment parameters
    if alignment_init_params:
        # Validate initial parameters
        is_valid, error_msg = validate_alignment_params(alignment_init_params)
        if not is_valid:
            logger.error(f"Invalid initial alignment parameters: {error_msg}")
            logger.info("Using default initial parameters (all zeros)")
            x0 = np.zeros(7)
        else:
            x0 = np.array(alignment_init_params)
            logger.info(f"Using provided initial parameters: {x0}")
    else:
        x0 = np.zeros(7)
        logger.info("Using default initial parameters (all zeros)")
        
    # If time shift is fixed, only optimize 6 parameters instead of 7
    if not optimize_time_shift:
        x0 = x0[:6]  # Remove time shift from optimization parameters
        logger.info("Time shift fixed to: %s seconds", fix_time_shift)

    # Set up bounds
    bounds = [(None, None)] * len(x0)
    
    # Set rotation bounds based on max_rotation_deg or use default
    if max_rotation_deg is not None:
        max_rotation_rad = np.radians(max_rotation_deg)
        logger.info("Maximum rotation set to: %s degrees (%s radians)", 
                    max_rotation_deg, max_rotation_rad)
        # Rotation parameters are at indices 3, 4, 5
        bounds[3] = (x0[3]-max_rotation_rad, x0[3]+max_rotation_rad)
        bounds[4] = (x0[4]-max_rotation_rad, x0[4]+max_rotation_rad)
        bounds[5] = (x0[5]-max_rotation_rad, x0[5]+max_rotation_rad)
    else:
        # Use default bounds (±π/32 around initial values)
        if len(x0) > 3:
            bounds[3] = (x0[3] - np.pi / 32, x0[3] + np.pi / 32)
        if len(x0) > 4:
            bounds[4] = (x0[4] - np.pi / 32, x0[4] + np.pi / 32)
        if len(x0) > 5:
            bounds[5] = (x0[5] - np.pi / 32, x0[5] + np.pi / 32)

    logger.info("Aligning optitrack data with gantry data...")
    logger.info("Optimizing %d parameters: %s", len(x0), 
                "translation(3) + rotation(3)" + (" + time_shift(1)" if optimize_time_shift else ""))
    
    # Test initial parameters before optimization
    try:
        initial_error = coord_mse(df_gantry_tr, coord_transform_array(x0, df_optitrack_tr))
        logger.info(f"Initial error with starting parameters: {initial_error:.6f}")
        
        if initial_error >= 1e6:
            logger.warning("Initial parameters produce very high error. Consider adjusting initial values.")
    except Exception as e:
        logger.error(f"Error evaluating initial parameters: {e}")
        raise
    
    res = scp.optimize.minimize(
        fun=lambda x: coord_mse(
            df_gantry_tr, coord_transform_array(x, df_optitrack_tr)
        ),
        x0=x0,
        bounds=bounds,
        tol=1e-9,
        options={"disp": True, "maxiter": 1000},
        callback=lambda intermediate_result: print(
            f"fval: {getattr(intermediate_result, 'fun', intermediate_result)}"
        ),
        method="Powell",
    )

    # Check optimization result
    if not res.success:
        logger.warning(f"Optimization did not converge: {res.message}")
    
    # Validate optimized parameters
    if optimize_time_shift:
        alignment_params = res.x
    else:
        # Add the fixed time shift to the optimized parameters
        alignment_params = np.concatenate([res.x, [fix_time_shift]])
    
    # Final validation
    is_valid, error_msg = validate_alignment_params(alignment_params.tolist())
    if not is_valid:
        logger.error(f"Optimized alignment parameters are invalid: {error_msg}")
        raise ValueError(f"Optimization produced invalid parameters: {error_msg}")
    
    logger.info("Alignment completed. Parameters: %s", alignment_params)

    # -------------------------------------------------------------------------
    # Apply bad frames filtering if provided
    # -------------------------------------------------------------------------

    if bad_frames:
        # Apply bad frames to the data used for final error calculation
        coord_cols = [col for col in df.columns if col not in ("time", "frame")]
        for start, end in bad_frames:
            df.loc[start:end, coord_cols] = np.nan

    # -------------------------------------------------------------------------
    # Calculate final alignment error
    # -------------------------------------------------------------------------

    # Transform the optitrack data with the alignment parameters
    df_optitrack_aligned = coord_transform(
        df[["time", "RB.X", "RB.Y", "RB.Z"]].rename(columns={"RB.X": "x", "RB.Y": "y", "RB.Z": "z"}),
        [
            TransformShiftXYZ(alignment_params[0], alignment_params[1], alignment_params[2]),
            TransformRotate("x", alignment_params[3]),
            TransformRotate("y", alignment_params[4]),
            TransformRotate("z", alignment_params[5]),
            TransformShiftT(alignment_params[6]),
        ],
    )

    # Calculate final MSE
    df_gantry_tr = df[["time", "GAN.X", "GAN.Y", "GAN.Z"]]
    df_gantry_tr.columns = ["time", "x", "y", "z"]
    
    final_error = coord_mse(df_gantry_tr, df_optitrack_aligned)

    return alignment_params, final_error, optimization_sample_count


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    logger = logging.getLogger(__name__)

    parser = argparse.ArgumentParser(
        description="Run alignment of the Optitrack data with gantry data (translation and rotation only)",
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
        "--alignment",
        help="Path to save the alignment parameters file (.npy format)",
        type=str,
        default=None,
    )

    parser.add_argument(
        "--alignment-json",
        help="Path to save the alignment parameters in JSON format",
        type=str,
        default=None,
    )

    parser.add_argument(
        "--remove-bad-frames",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Remove bad frames from the data",
    )

    parser.add_argument(
        "--bad-frames",
        type=str,
        default="bad_frames.json",
        help="Path to bad frames data file",
    )

    parser.add_argument(
        "--alignment-init",
        type=str,
        default=str(SCRIPT_DIR / "alignment_init.json"),
        help="Path to the alignment initial parameters file",
    )

    parser.add_argument(
        "--fix-time-shift",
        type=float,
        help="Fix time shift to this value (seconds)",
        default=None,
    )

    parser.add_argument(
        "--max-rotation",
        type=float,
        help="Maximum allowed rotation in degrees",
        default=None,
    )

    args = parser.parse_args()

    keep_alignment = False

    if args.alignment and os.path.exists(args.alignment):
        response = input("Alignment file already exists. Do you want to delete it? (y/N): ")
        if response.lower() == 'y':
            print("Removing existing alignment file...")
            os.remove(args.alignment)
            keep_alignment = False
        else:
            keep_alignment = True

    if keep_alignment:
        print("Using existing alignment parameters...")
        alignment_params = np.load(args.alignment)
        print(f"Loaded alignment parameters: {alignment_params}")
        sys.exit(0)

    bad_frames = None
    if args.remove_bad_frames: 
        if not os.path.exists(args.bad_frames):
            print(f"Bad frames file not found: {args.bad_frames}")
            sys.exit(1)
        print(f"Loading bad frames from: {args.bad_frames}")
        bad_frames = load_bad_frames(args.bad_frames)

    alignment_init_params = None
    if args.alignment_init:
        if not os.path.exists(args.alignment_init):
            print(f"Alignment initial parameters file not found: {args.alignment_init}")
            sys.exit(1)
        print(f"Loading alignment initial parameters from: {args.alignment_init}")
        with open(args.alignment_init, "r") as f:
            alignment_init_params = json.load(f)

    # Get the alignment parameters
    alignment_params, final_error, sample_count = get_aligned_data(
        args.gantry,
        args.optitrack,
        bad_frames=bad_frames,
        alignment_init_params=alignment_init_params,
        fix_time_shift=args.fix_time_shift,
        max_rotation_deg=args.max_rotation,
    )

    print("\n" + "="*60)
    print("ALIGNMENT RESULTS")
    print("="*60)
    print(f"Translation (x, y, z): {alignment_params[:3]}")
    print(f"Rotation (x, y, z) [rad]: {alignment_params[3:6]}")
    print(f"Rotation (x, y, z) [deg]: {np.degrees(alignment_params[3:6])}")
    print(f"Time shift [s]: {alignment_params[6]}")
    print(f"Final alignment error (MSE): {final_error:.6f}")
    print(f"Input samples used for optimization: {sample_count}")
    print("="*60)
    
    # Save the alignment parameters
    if args.alignment:
        np.save(args.alignment, alignment_params)
        print(f"Alignment parameters saved to: {args.alignment}")

    # Save JSON format if requested
    if args.alignment_json:
        save_alignment_json(alignment_params, final_error, sample_count, args.alignment_json, 
                          args.gantry, args.optitrack)
        print(f"Alignment parameters saved to JSON: {args.alignment_json}") 
