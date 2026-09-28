#!/usr/bin/env python3
"""
Generate ground truth CSV files for OptiTrack objects based on gantry trajectory.

This script takes a gantry trajectory and applies the relative positions from 
the still take (best quality measurements) to generate the absolute positions 
of all tracked objects (Gantry, UWB_tag, FTM_tag, Feet) for each time instant.

Two CSV files are generated:
1. {take}_ground_truth_gantry.csv - positions in gantry coordinate system
2. {take}_ground_truth_optitrack.csv - positions in OptiTrack coordinate system

The alignment parameters from random2_alignment.json are used for coordinate 
system conversion, and timing is corrected with the detected time offset.
"""

import argparse
import json
import logging
import os
import sys
from pathlib import Path
from typing import Dict, Tuple
import pandas as pd
import numpy as np

# Import utilities from the same directory
from coordinates_utils import (
    TransformShiftXYZ,
    TransformRotate,
    TransformShiftT,
    coord_transform
)

SCRIPT_DIR = Path(__file__).resolve().parent
DATA_DIR = Path(
    os.environ.get("ROBOLOC_G_DATA_DIR", SCRIPT_DIR.parent / "data" / "roboloc-g")
).expanduser().resolve()


def setup_logging(verbose: bool = False):
    """Setup logging configuration."""
    level = logging.INFO if verbose else logging.WARNING
    logging.basicConfig(
        level=level,
        format='%(asctime)s - %(levelname)s - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )


def load_gantry_trajectory(csv_file: str) -> pd.DataFrame:
    """
    Load gantry trajectory from CSV file.
    
    Args:
        csv_file: Path to gantry CSV file
        
    Returns:
        DataFrame with columns: time, x, y, z (all in mm)
    """
    logging.info(f"Loading gantry trajectory: {csv_file}")
    df = pd.read_csv(csv_file)
    
    # Ensure required columns exist
    required_cols = ['time', 'x', 'y', 'z']
    missing_cols = [col for col in required_cols if col not in df.columns]
    if missing_cols:
        raise ValueError(f"Missing required columns in gantry CSV: {missing_cols}")
    
    logging.info(f"Loaded {len(df)} trajectory points")
    return df


def load_relative_positions_gantry(json_file: str) -> Dict:
    """
    Load relative positions from JSON file.
    
    Args:
        json_file: Path to relative positions JSON file
        
    Returns:
        Dictionary with relative positions for each object in gantry coordinates
    """
    logging.info(f"Loading relative positions: {json_file}")
    with open(json_file, 'r') as f:
        relative_data = json.load(f)
    
    # Extract mean relative positions for each object
    relative_positions = {}
    for obj_name, obj_data in relative_data.items():
        if obj_data.get('status') == 'analyzed':
            rel_pos = obj_data['mean_gantry_relative_position']
            relative_positions[obj_name] = {
                'x': rel_pos['x'],
                'y': rel_pos['y'], 
                'z': rel_pos['z']
            }
            logging.info(f"Loaded relative position for {obj_name}: "
                        f"({rel_pos['x']:.2f}, {rel_pos['y']:.2f}, {rel_pos['z']:.2f}) mm")
    
    return relative_positions


def load_alignment_parameters(json_file: str) -> Tuple[Dict, float]:
    """
    Load alignment parameters from JSON file.
    
    Args:
        json_file: Path to alignment JSON file
        
    Returns:
        Tuple of (alignment_parameters, time_shift_seconds)
    """
    logging.info(f"Loading alignment parameters: {json_file}")
    with open(json_file, 'r') as f:
        alignment_data = json.load(f)
    
    alignment_params = alignment_data["alignment_parameters"]
    time_shift = alignment_params["time_shift"]["t_shift_seconds"]
    
    logging.info(f"Time shift: {time_shift:.6f} seconds")
    return alignment_params, time_shift


def calculate_absolute_positions_gantry(gantry_df: pd.DataFrame, 
                                       relative_positions: Dict) -> pd.DataFrame:
    """
    Calculate absolute positions of all objects in gantry coordinate system.
    
    Args:
        gantry_df: DataFrame with gantry trajectory
        relative_positions: Dictionary with relative positions for each object
        
    Returns:
        DataFrame with absolute positions in gantry coordinates
    """
    logging.info("Calculating absolute positions in gantry coordinates...")
    
    result_df = gantry_df[['time']].copy()
    
    # Add Grua (gantry) position - this is the reference
    result_df['Grua.X'] = gantry_df['x']
    result_df['Grua.Y'] = gantry_df['y'] 
    result_df['Grua.Z'] = gantry_df['z']
    
    # Add other objects by applying relative positions
    for obj_name, rel_pos in relative_positions.items():
        if obj_name != 'Grua':  # Skip reference object
            result_df[f'{obj_name}.X'] = gantry_df['x'] + rel_pos['x']
            result_df[f'{obj_name}.Y'] = gantry_df['y'] + rel_pos['y']
            result_df[f'{obj_name}.Z'] = gantry_df['z'] + rel_pos['z']
    
    logging.info(f"Generated absolute positions for {len(result_df)} time points")
    return result_df


def transform_to_optitrack_coordinates(gantry_df: pd.DataFrame, 
                                     alignment_params: Dict,
                                     apply_time_shift: bool = False) -> pd.DataFrame:
    """
    Transform gantry coordinates to OptiTrack coordinates using inverse alignment.
    
    The alignment parameters are designed to transform OptiTrack -> Gantry.
    To go from Gantry -> OptiTrack, we need to apply the inverse transformation.
    
    Args:
        gantry_df: DataFrame with positions in gantry coordinates
        alignment_params: Alignment parameters for coordinate transformation
        apply_time_shift: Whether to apply time shift to output (default: False)
        
    Returns:
        DataFrame with positions in OptiTrack coordinates
    """
    logging.info("Transforming to OptiTrack coordinates...")
    
    result_df = gantry_df.copy()
    
    # Get object names (exclude time column)
    object_cols = [col for col in gantry_df.columns if col != 'time']
    object_names = list(set([col.split('.')[0] for col in object_cols]))
    
    # Extract alignment parameters
    x_shift = alignment_params["translation"]["x_shift_mm"]
    y_shift = alignment_params["translation"]["y_shift_mm"]
    z_shift = alignment_params["translation"]["z_shift_mm"]
    
    x_rot = alignment_params["rotation"]["x_rotation_rad"]
    y_rot = alignment_params["rotation"]["y_rotation_rad"]
    z_rot = alignment_params["rotation"]["z_rotation_rad"]
    
    # Transform each object's coordinates using INVERSE alignment
    # The original transformation is: OptiTrack -> Gantry
    # We need: Gantry -> OptiTrack (inverse)
    # NOTE: We do NOT apply time shift as a coordinate transformation since it uses 
    # interpolation and can create NaN values. Time shift is handled separately.
    for obj_name in object_names:
        x_col = f'{obj_name}.X'
        y_col = f'{obj_name}.Y'
        z_col = f'{obj_name}.Z'
        
        if all(col in gantry_df.columns for col in [x_col, y_col, z_col]):
            # Create temporary DataFrame for this object (without time shift transformation)
            obj_df = pd.DataFrame({
                'time': gantry_df['time'],
                'x': gantry_df[x_col],
                'y': gantry_df[y_col],
                'z': gantry_df[z_col]
            })
            
            # Apply INVERSE coordinate transformations only (no time shift here)
            # Original order: Translate -> Rotate X -> Rotate Y -> Rotate Z -> Time shift
            # Inverse order: -Rotate Z -> -Rotate Y -> -Rotate X -> -Translate
            transformed_df = coord_transform(
                obj_df,
                [
                    TransformRotate("z", -z_rot),  # Reverse Z rotation
                    TransformRotate("y", -y_rot),  # Reverse Y rotation
                    TransformRotate("x", -x_rot),  # Reverse X rotation
                    TransformShiftXYZ(-x_shift, -y_shift, -z_shift),  # Reverse translation
                ]
            )
            
            # Update result DataFrame with transformed coordinates
            result_df[x_col] = transformed_df['x']
            result_df[y_col] = transformed_df['y']
            result_df[z_col] = transformed_df['z']
    
    # Apply time shift only if requested
    if apply_time_shift:
        time_shift = alignment_params["time_shift"]["t_shift_seconds"]
        result_df['time'] = result_df['time'] - time_shift
        logging.info(f"Applied time shift: -{time_shift:.6f} seconds (gantry -> OptiTrack timing)")
    else:
        logging.info("Time shift not applied (keeping original gantry times)")
    
    logging.info("Coordinate transformation completed")
    return result_df


def apply_time_shift_to_gantry(gantry_df: pd.DataFrame, 
                              alignment_params: Dict) -> pd.DataFrame:
    """
    Apply time shift to gantry DataFrame for consistent time indexing.
    
    Args:
        gantry_df: DataFrame with gantry coordinates
        alignment_params: Alignment parameters containing time shift
        
    Returns:
        DataFrame with time-shifted gantry coordinates
    """
    result_df = gantry_df.copy()
    time_shift = alignment_params["time_shift"]["t_shift_seconds"]
    result_df['time'] = result_df['time'] - time_shift
    logging.info(f"Applied time shift to gantry coordinates: -{time_shift:.6f} seconds (gantry -> OptiTrack timing)")
    return result_df


def save_ground_truth_csv(df: pd.DataFrame, output_file: str, coordinate_system: str):
    """
    Save ground truth data to CSV file.
    
    Args:
        df: DataFrame with ground truth data
        output_file: Output CSV file path
        coordinate_system: Name of coordinate system for logging
    """
    logging.info(f"Saving {coordinate_system} ground truth: {output_file}")
    
    """
    # Round coordinates to reasonable precision (0.01 mm)
    for col in df.columns:
        if col != 'time':
            df[col] = df[col].round(2)
    """
    
    df.to_csv(output_file, index=False)
    logging.info(f"Saved {len(df)} data points to {output_file}")


def main():
    parser = argparse.ArgumentParser(
        description="Generate ground truth CSV files for OptiTrack objects"
    )
    parser.add_argument(
        "take_name", 
        help="Name of the take (e.g., 'random2', 'circle')"
    )
    parser.add_argument(
        "--gantry-csv",
        help="Path to gantry CSV file (default: GANTRY_MEASUREMENTS/{take}_gantry.csv in the data directory)"
    )
    parser.add_argument(
        "--relative-positions",
        default=str(SCRIPT_DIR / "relative_position_results" / "still_relative_positions.json"),
        help="Path to relative positions JSON file"
    )
    parser.add_argument(
        "--alignment-json", 
        default=str(SCRIPT_DIR / "alignment_results" / "random2_alignment.json"),
        help="Path to alignment JSON file"
    )
    parser.add_argument(
        "--output-dir",
        default=str(DATA_DIR / "generated" / "ground_truth_results"),
        help="Output directory for ground truth CSV files"
    )
    parser.add_argument(
        "--apply-time-shift",
        action="store_true",
        help="Apply time shift from alignment to convert both output CSVs to OptiTrack timing (subtracts time shift)"
    )
    parser.add_argument(
        "--verbose", "-v",
        action="store_true",
        help="Enable verbose logging"
    )
    
    args = parser.parse_args()
    setup_logging(args.verbose)
    
    # Set default gantry CSV path if not provided
    if not args.gantry_csv:
        args.gantry_csv = str(
            DATA_DIR / "GANTRY_MEASUREMENTS" / f"{args.take_name}_gantry.csv"
        )
    
    # Create output directory
    os.makedirs(args.output_dir, exist_ok=True)
    
    try:
        # Load input data
        gantry_df = load_gantry_trajectory(args.gantry_csv)
        relative_positions = load_relative_positions_gantry(args.relative_positions) 
        alignment_params, time_shift = load_alignment_parameters(args.alignment_json)
        
        # Generate ground truth in gantry coordinates
        logging.info("Generating ground truth in gantry coordinates...")
        gantry_ground_truth = calculate_absolute_positions_gantry(gantry_df, relative_positions)
        
        # Transform to OptiTrack coordinates  
        logging.info("Generating ground truth in OptiTrack coordinates...")
        optitrack_ground_truth = transform_to_optitrack_coordinates(
            gantry_ground_truth, alignment_params, apply_time_shift=args.apply_time_shift
        )
        
        # Apply time shift to gantry coordinates if requested (for consistent time indexing)
        if args.apply_time_shift:
            logging.info("Applying time shift to gantry coordinates for consistent time indexing...")
            gantry_ground_truth = apply_time_shift_to_gantry(gantry_ground_truth, alignment_params)
        
        # Save output files
        gantry_output = os.path.join(args.output_dir, f"{args.take_name}_ground_truth_gantry.csv")
        optitrack_output = os.path.join(args.output_dir, f"{args.take_name}_ground_truth_optitrack.csv")
        
        save_ground_truth_csv(gantry_ground_truth, gantry_output, "gantry")
        save_ground_truth_csv(optitrack_ground_truth, optitrack_output, "OptiTrack")
        
        # Log time synchronization status
        if args.apply_time_shift:
            logging.info("Both CSV files converted to OptiTrack timing (time shift subtracted)")
        else:
            logging.info("Both CSV files have original gantry timestamps (no time shift applied)")
        
        logging.info("Ground truth generation completed successfully!")
        
    except Exception as e:
        logging.error(f"Error generating ground truth: {e}")
        sys.exit(1)


if __name__ == "__main__":
    main()
