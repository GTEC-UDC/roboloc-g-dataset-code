#!/usr/bin/env python3
"""
Analyze relative positions of objects to the "Grua" object in OptiTrack data.

This script reads OptiTrack CSV files and calculates the relative positions 
of all tracked objects to the "Grua" object. Since all objects are fixed 
to the same structure, their relative positions should remain constant.

Optionally, when an alignment JSON file is provided, the script also outputs
the relative positions in gantry coordinates.

All calculations are performed in millimeters to be consistent with the 
alignment parameters.
"""

import argparse
import json
import logging
import os
import sys
from pathlib import Path
from typing import Dict, List, Tuple, Optional
import pandas as pd
import numpy as np

# Import utilities from the same directory
from data import load_optitrack_data, load_optitrack_metadata
from coordinates_utils import (
    TransformShiftXYZ,
    TransformRotate,
    TransformShiftT,
    coord_transform,
)


def get_length_unit_conversion_factor(metadata: Dict) -> float:
    """
    Get conversion factor from OptiTrack units to millimeters.
    
    Args:
        metadata: OptiTrack metadata dictionary
        
    Returns:
        Conversion factor to convert OptiTrack data to millimeters
    """
    # Read the full metadata line to get Length Units
    length_units = metadata.get("Length Units", "Millimeters")
    
    # Define conversion factors to millimeters
    unit_conversion_map = {
        "Millimeters": 1.0,
        "Centimeters": 10.0,
        "Meters": 1000.0,
        "Inches": 25.4,
        "Feet": 304.8
    }
    
    if length_units not in unit_conversion_map:
        logging.warning(f"Unknown length unit '{length_units}'. Assuming millimeters.")
        return 1.0
    
    return unit_conversion_map[length_units]


def load_full_optitrack_metadata(csv_file: str) -> Dict:
    """
    Load complete OptiTrack metadata including Length Units.
    
    Args:
        csv_file: Path to the OptiTrack CSV file
        
    Returns:
        Dictionary with all metadata fields
    """
    with open(csv_file, 'r') as f:
        line = f.readline().strip()
    
    items = line.split(",")
    metadata = {k: v for k, v in zip(items[::2], items[1::2]) if k}
    
    return metadata


def parse_optitrack_objects(csv_file: str) -> Dict[str, Dict[str, int]]:
    """
    Parse OptiTrack CSV header to detect rigid body objects and their column indices.
    
    Args:
        csv_file: Path to the OptiTrack CSV file
        
    Returns:
        Dictionary with object names as keys and their XYZ column indices
    """
    objects = {}
    
    with open(csv_file, 'r') as f:
        # Read header rows
        header_rows = []
        for i in range(7):
            header_rows.append(f.readline().strip().split(','))
    
    # Row indices in OptiTrack CSV:
    # 0: Metadata
    # 1: More metadata  
    # 2: Type (Rigid Body, Rigid Body Marker, etc.)
    # 3: Name (object names)
    # 4: ID
    # 5: Component (Position, Rotation)
    # 6: Coordinate (X, Y, Z, W)
    
    types_row = header_rows[2]
    names_row = header_rows[3]
    components_row = header_rows[5]
    coords_row = header_rows[6]
    
    # Find rigid body objects with Position data
    for col_idx in range(len(coords_row)):
        if col_idx < 2:  # Skip Frame and Time columns
            continue
            
        col_type = types_row[col_idx] if col_idx < len(types_row) else ""
        col_name = names_row[col_idx] if col_idx < len(names_row) else ""
        col_component = components_row[col_idx] if col_idx < len(components_row) else ""
        col_coord = coords_row[col_idx] if col_idx < len(coords_row) else ""
        
        # Only process Rigid Body Position columns (not markers or rotation)
        if (col_type == "Rigid Body" and 
            col_component == "Position" and 
            col_coord in ["X", "Y", "Z"] and
            ":Marker" not in col_name):  # Exclude individual markers
            
            obj_name = col_name
            
            if obj_name not in objects:
                objects[obj_name] = {}
                
            objects[obj_name][f"{col_coord.lower()}_col"] = col_idx
    
    # Filter to only include objects that have all XYZ coordinates
    complete_objects = {
        name: info for name, info in objects.items() 
        if "x_col" in info and "y_col" in info and "z_col" in info
    }
    
    return complete_objects


def load_optitrack_positions(csv_file: str, objects: Dict[str, Dict[str, int]], 
                           unit_conversion: float) -> pd.DataFrame:
    """
    Load position data for detected objects from OptiTrack CSV.
    
    Args:
        csv_file: Path to the OptiTrack CSV file
        objects: Dictionary of object names and their column indices
        unit_conversion: Factor to convert to millimeters
        
    Returns:
        DataFrame with time and XYZ positions for each object (in millimeters)
    """
    # Read the CSV data, skipping the header rows
    df = pd.read_csv(csv_file, header=None, skiprows=7)
    
    # Create result DataFrame starting with time
    result_df = pd.DataFrame({
        'frame': df.iloc[:, 0],
        'time': df.iloc[:, 1]
    })
    
    # Add position columns for each object (convert to millimeters)
    for obj_name, indices in objects.items():
        try:
            x_data = df.iloc[:, indices['x_col']].astype(float) * unit_conversion
            y_data = df.iloc[:, indices['y_col']].astype(float) * unit_conversion
            z_data = df.iloc[:, indices['z_col']].astype(float) * unit_conversion
            
            result_df[f'{obj_name}.X'] = x_data
            result_df[f'{obj_name}.Y'] = y_data
            result_df[f'{obj_name}.Z'] = z_data
            
        except (ValueError, KeyError) as e:
            logging.warning(f"Could not load data for object {obj_name}: {e}")
            continue
    
    return result_df


def parse_arguments():
    """Parse command line arguments."""
    parser = argparse.ArgumentParser(
        description="Analyze relative positions of objects to Grua in OptiTrack data",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    
    parser.add_argument(
        "optitrack_csv",
        type=str,
        help="Path to the OptiTrack CSV file to analyze",
    )
    
    parser.add_argument(
        "--alignment-json",
        type=str,
        help="Path to alignment JSON file to also provide relative positions in gantry coordinates",
        default=None,
    )
    
    parser.add_argument(
        "--reference-object",
        type=str,
        default="Grua",
        help="Name of the reference object to calculate relative positions to",
    )
    
    parser.add_argument(
        "--output-csv",
        type=str,
        help="Path to save the analysis results as CSV",
        default=None,
    )
    
    parser.add_argument(
        "--output-json",
        type=str,
        help="Path to save the analysis results as JSON",
        default=None,
    )
    
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Enable verbose logging",
    )
    
    return parser.parse_args()


def setup_logging(verbose: bool):
    """Setup logging configuration."""
    level = logging.DEBUG if verbose else logging.INFO
    logging.basicConfig(
        level=level,
        format="%(asctime)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S"
    )


def calculate_relative_positions(df: pd.DataFrame, reference_object: str, objects: List[str]) -> pd.DataFrame:
    """
    Calculate relative positions of all objects to the reference object.
    
    Args:
        df: DataFrame with position data for all objects (in mm)
        reference_object: Name of the reference object (e.g., "Grua")
        objects: List of all object names
        
    Returns:
        DataFrame with relative positions and distances (in mm)
    """
    result_df = df[['frame', 'time']].copy()
    
    # Get reference object coordinates
    ref_x = df[f'{reference_object}.X']
    ref_y = df[f'{reference_object}.Y'] 
    ref_z = df[f'{reference_object}.Z']
    
    # Calculate relative positions for all other objects
    for obj_name in objects:
        if obj_name == reference_object:
            continue
            
        # Get object coordinates
        obj_x = df[f'{obj_name}.X']
        obj_y = df[f'{obj_name}.Y']
        obj_z = df[f'{obj_name}.Z']
        
        # Calculate relative positions
        rel_x = obj_x - ref_x
        rel_y = obj_y - ref_y
        rel_z = obj_z - ref_z
        
        # Calculate distance
        distance = np.sqrt(rel_x**2 + rel_y**2 + rel_z**2)
        
        # Add to result DataFrame
        result_df[f'{obj_name}_rel_X'] = rel_x
        result_df[f'{obj_name}_rel_Y'] = rel_y
        result_df[f'{obj_name}_rel_Z'] = rel_z
        result_df[f'{obj_name}_distance'] = distance
        
        # Also add absolute positions for reference
        result_df[f'{obj_name}_abs_X'] = obj_x
        result_df[f'{obj_name}_abs_Y'] = obj_y
        result_df[f'{obj_name}_abs_Z'] = obj_z
    
    # Add reference object absolute positions
    result_df[f'{reference_object}_abs_X'] = ref_x
    result_df[f'{reference_object}_abs_Y'] = ref_y
    result_df[f'{reference_object}_abs_Z'] = ref_z
    
    return result_df


def calculate_position_statistics(df: pd.DataFrame, objects: List[str], reference_object: str) -> Dict:
    """
    Calculate statistics for relative positions to assess their consistency.
    
    Args:
        df: DataFrame with relative position data (in mm)
        objects: List of all object names
        reference_object: Name of the reference object
        
    Returns:
        Dictionary with statistics for each object (in mm)
    """
    stats = {}
    
    for obj_name in objects:
        if obj_name == reference_object:
            continue
            
        obj_stats = {}
        
        # Get relative position columns
        rel_x = df[f'{obj_name}_rel_X'].dropna()
        rel_y = df[f'{obj_name}_rel_Y'].dropna()
        rel_z = df[f'{obj_name}_rel_Z'].dropna()
        distance = df[f'{obj_name}_distance'].dropna()
        
        if len(rel_x) == 0:
            obj_stats['status'] = 'no_data'
            stats[obj_name] = obj_stats
            continue
            
        # Calculate mean relative position
        obj_stats['mean_relative_position'] = {
            'x': float(rel_x.mean()),
            'y': float(rel_y.mean()),
            'z': float(rel_z.mean())
        }
        
        # Calculate standard deviation (should be small for fixed objects)
        obj_stats['std_relative_position'] = {
            'x': float(rel_x.std()),
            'y': float(rel_y.std()),
            'z': float(rel_z.std())
        }
        
        # Calculate distance statistics
        obj_stats['distance_stats'] = {
            'mean': float(distance.mean()),
            'std': float(distance.std()),
            'min': float(distance.min()),
            'max': float(distance.max())
        }
        
        # Calculate position consistency (coefficient of variation)
        obj_stats['position_consistency'] = {
            'x_cv': float(abs(rel_x.std() / rel_x.mean())) if rel_x.mean() != 0 else 0,
            'y_cv': float(abs(rel_y.std() / rel_y.mean())) if rel_y.mean() != 0 else 0,
            'z_cv': float(abs(rel_z.std() / rel_z.mean())) if rel_z.mean() != 0 else 0,
            'distance_cv': float(distance.std() / distance.mean()) if distance.mean() != 0 else 0
        }
        
        # Quality assessment (thresholds in mm)
        max_std = max(obj_stats['std_relative_position'].values())
        distance_cv = obj_stats['position_consistency']['distance_cv']
        
        if max_std < 1.0 and distance_cv < 0.01:  # Very stable (sub-mm, <1% variation)
            obj_stats['quality'] = 'excellent'
        elif max_std < 5.0 and distance_cv < 0.05:  # Stable (5mm, <5% variation)
            obj_stats['quality'] = 'good'
        elif max_std < 10.0 and distance_cv < 0.1:  # Moderate (1cm, <10% variation)
            obj_stats['quality'] = 'fair'
        else:
            obj_stats['quality'] = 'poor'
        
        obj_stats['valid_samples'] = len(rel_x)
        obj_stats['status'] = 'analyzed'
        
        stats[obj_name] = obj_stats
    
    return stats


def load_alignment_parameters(json_file: str) -> Dict:
    """
    Load alignment parameters from JSON file.
    
    Args:
        json_file: Path to the alignment JSON file
        
    Returns:
        Dictionary with alignment parameters
    """
    with open(json_file, 'r') as f:
        alignment_data = json.load(f)
    
    return alignment_data["alignment_parameters"]


def transform_to_gantry_coordinates(df: pd.DataFrame, alignment_params: Dict, objects: List[str]) -> pd.DataFrame:
    """
    Transform OptiTrack coordinates to gantry coordinates using alignment parameters.
    
    Args:
        df: DataFrame with OptiTrack position data (in mm)
        alignment_params: Alignment parameters from JSON file
        objects: List of object names
        
    Returns:
        DataFrame with additional gantry coordinate columns (in mm)
    """
    result_df = df.copy()
    
    # Extract alignment parameters (already in mm)
    x_shift = alignment_params["translation"]["x_shift_mm"]
    y_shift = alignment_params["translation"]["y_shift_mm"]
    z_shift = alignment_params["translation"]["z_shift_mm"]
    
    x_rot = alignment_params["rotation"]["x_rotation_rad"]
    y_rot = alignment_params["rotation"]["y_rotation_rad"] 
    z_rot = alignment_params["rotation"]["z_rotation_rad"]
    
    t_shift = alignment_params["time_shift"]["t_shift_seconds"]
    
    # Transform coordinates for each object
    for obj_name in objects:
        # Create temporary DataFrame for this object
        obj_df = pd.DataFrame({
            'time': df['time'],
            'x': df[f'{obj_name}_abs_X'],
            'y': df[f'{obj_name}_abs_Y'],
            'z': df[f'{obj_name}_abs_Z']
        })
        
        # Apply transformations in the same order as the alignment process
        transformed_df = coord_transform(
            obj_df,
            [
                TransformShiftXYZ(x_shift, y_shift, z_shift),
                TransformRotate("x", x_rot),
                TransformRotate("y", y_rot),
                TransformRotate("z", z_rot),
                TransformShiftT(t_shift),
            ]
        )
        
        # Add transformed coordinates to result
        result_df[f'{obj_name}_gantry_X'] = transformed_df['x']
        result_df[f'{obj_name}_gantry_Y'] = transformed_df['y']
        result_df[f'{obj_name}_gantry_Z'] = transformed_df['z']
    
    return result_df


def calculate_gantry_relative_positions(df: pd.DataFrame, reference_object: str, objects: List[str]) -> pd.DataFrame:
    """
    Calculate relative positions in gantry coordinates.
    
    Args:
        df: DataFrame with gantry coordinate data (in mm)
        reference_object: Name of the reference object
        objects: List of all object names
        
    Returns:
        DataFrame with additional gantry relative position columns (in mm)
    """
    result_df = df.copy()
    
    # Get reference object gantry coordinates
    ref_x = df[f'{reference_object}_gantry_X']
    ref_y = df[f'{reference_object}_gantry_Y']
    ref_z = df[f'{reference_object}_gantry_Z']
    
    # Calculate relative positions in gantry coordinates
    for obj_name in objects:
        if obj_name == reference_object:
            continue
            
        # Get object gantry coordinates
        obj_x = df[f'{obj_name}_gantry_X']
        obj_y = df[f'{obj_name}_gantry_Y']
        obj_z = df[f'{obj_name}_gantry_Z']
        
        # Calculate relative positions
        rel_x = obj_x - ref_x
        rel_y = obj_y - ref_y
        rel_z = obj_z - ref_z
        
        # Calculate distance
        distance = np.sqrt(rel_x**2 + rel_y**2 + rel_z**2)
        
        # Add to result DataFrame
        result_df[f'{obj_name}_gantry_rel_X'] = rel_x
        result_df[f'{obj_name}_gantry_rel_Y'] = rel_y
        result_df[f'{obj_name}_gantry_rel_Z'] = rel_z
        result_df[f'{obj_name}_gantry_distance'] = distance
    
    return result_df


def calculate_gantry_statistics(df: pd.DataFrame, objects: List[str], reference_object: str) -> Dict:
    """
    Calculate statistics for relative positions in gantry coordinates.
    
    Args:
        df: DataFrame with gantry relative position data (in mm)
        objects: List of all object names
        reference_object: Name of the reference object
        
    Returns:
        Dictionary with gantry coordinate statistics for each object (in mm)
    """
    stats = {}
    
    for obj_name in objects:
        if obj_name == reference_object:
            continue
            
        obj_stats = {}
        
        # Get gantry relative position columns
        rel_x = df[f'{obj_name}_gantry_rel_X'].dropna()
        rel_y = df[f'{obj_name}_gantry_rel_Y'].dropna()
        rel_z = df[f'{obj_name}_gantry_rel_Z'].dropna()
        distance = df[f'{obj_name}_gantry_distance'].dropna()
        
        if len(rel_x) == 0:
            obj_stats['status'] = 'no_data'
            stats[obj_name] = obj_stats
            continue
            
        # Calculate mean relative position in gantry coordinates
        obj_stats['mean_gantry_relative_position'] = {
            'x': float(rel_x.mean()),
            'y': float(rel_y.mean()),
            'z': float(rel_z.mean())
        }
        
        # Calculate standard deviation in gantry coordinates
        obj_stats['std_gantry_relative_position'] = {
            'x': float(rel_x.std()),
            'y': float(rel_y.std()),
            'z': float(rel_z.std())
        }
        
        # Calculate distance statistics in gantry coordinates
        obj_stats['gantry_distance_stats'] = {
            'mean': float(distance.mean()),
            'std': float(distance.std()),
            'min': float(distance.min()),
            'max': float(distance.max())
        }
        
        obj_stats['valid_samples'] = len(rel_x)
        obj_stats['status'] = 'analyzed'
        
        stats[obj_name] = obj_stats
    
    return stats


def print_analysis_summary(stats: Dict, reference_object: str, has_gantry_data: bool, length_units: str):
    """
    Print a summary of the analysis results to the console.
    
    Args:
        stats: Dictionary with statistics for each object
        reference_object: Name of the reference object
        has_gantry_data: Whether gantry coordinate data is available
        length_units: Original units from OptiTrack data
    """
    print("\n" + "="*80)
    print("RELATIVE POSITION ANALYSIS SUMMARY")
    print("="*80)
    print(f"Reference object: {reference_object}")
    print(f"Original OptiTrack units: {length_units}")
    print(f"Analysis units: millimeters")
    print(f"Coordinate systems: OptiTrack" + (" + Gantry" if has_gantry_data else ""))
    print("="*80)
    
    for obj_name, obj_stats in stats.items():
        if obj_stats['status'] == 'no_data':
            print(f"\n{obj_name}: NO DATA AVAILABLE")
            continue
            
        print(f"\n{obj_name}:")
        print(f"  Quality: {obj_stats['quality'].upper()}")
        print(f"  Valid samples: {obj_stats['valid_samples']}")
        
        # OptiTrack coordinates
        print(f"  OptiTrack relative position (mm):")
        mean_pos = obj_stats['mean_relative_position']
        std_pos = obj_stats['std_relative_position']
        print(f"    Mean: X={mean_pos['x']:.2f}, Y={mean_pos['y']:.2f}, Z={mean_pos['z']:.2f}")
        print(f"    Std:  X={std_pos['x']:.2f}, Y={std_pos['y']:.2f}, Z={std_pos['z']:.2f}")
        
        dist_stats = obj_stats['distance_stats']
        print(f"  Distance from {reference_object}: {dist_stats['mean']:.2f} ± {dist_stats['std']:.2f} mm")
        print(f"    (Range: {dist_stats['min']:.2f} to {dist_stats['max']:.2f} mm)")
        
        # Gantry coordinates if available
        if has_gantry_data and 'mean_gantry_relative_position' in obj_stats:
            print(f"  Gantry relative position (mm):")
            gantry_mean = obj_stats['mean_gantry_relative_position']
            gantry_std = obj_stats['std_gantry_relative_position']
            print(f"    Mean: X={gantry_mean['x']:.2f}, Y={gantry_mean['y']:.2f}, Z={gantry_mean['z']:.2f}")
            print(f"    Std:  X={gantry_std['x']:.2f}, Y={gantry_std['y']:.2f}, Z={gantry_std['z']:.2f}")
            
            gantry_dist = obj_stats['gantry_distance_stats']
            print(f"  Gantry distance from {reference_object}: {gantry_dist['mean']:.2f} ± {gantry_dist['std']:.2f} mm")
        
        # Position consistency
        consistency = obj_stats['position_consistency']
        print(f"  Position consistency (coefficient of variation):")
        print(f"    Distance CV: {consistency['distance_cv']:.3f}")
        if consistency['distance_cv'] < 0.01:
            consistency_level = "Excellent (<1%)"
        elif consistency['distance_cv'] < 0.05:
            consistency_level = "Good (<5%)"
        elif consistency['distance_cv'] < 0.1:
            consistency_level = "Fair (<10%)"
        else:
            consistency_level = "Poor (≥10%)"
        print(f"    Assessment: {consistency_level}")
    
    print("\n" + "="*80)
    print("QUALITY LEGEND:")
    print("  Excellent: Position variation < 1mm, distance variation < 1%")
    print("  Good:      Position variation < 5mm, distance variation < 5%")
    print("  Fair:      Position variation < 10mm, distance variation < 10%")
    print("  Poor:      Position variation ≥ 10mm or distance variation ≥ 10%")
    print("="*80)


def main():
    """Main function."""
    args = parse_arguments()
    setup_logging(args.verbose)
    logger = logging.getLogger(__name__)
    
    # Validate input file exists
    if not os.path.exists(args.optitrack_csv):
        logger.error(f"OptiTrack CSV file not found: {args.optitrack_csv}")
        sys.exit(1)
    
    # Validate alignment JSON if provided
    if args.alignment_json and not os.path.exists(args.alignment_json):
        logger.error(f"Alignment JSON file not found: {args.alignment_json}")
        sys.exit(1)
    
    logger.info(f"Starting analysis of: {args.optitrack_csv}")
    logger.info(f"Reference object: {args.reference_object}")
    if args.alignment_json:
        logger.info(f"Using alignment file: {args.alignment_json}")
    
    # Load OptiTrack metadata to get units
    logger.info("Loading OptiTrack metadata...")
    full_metadata = load_full_optitrack_metadata(args.optitrack_csv)
    length_units = full_metadata.get("Length Units", "Unknown")
    unit_conversion = get_length_unit_conversion_factor(full_metadata)
    
    logger.info(f"OptiTrack units: {length_units}")
    logger.info(f"Unit conversion factor to mm: {unit_conversion}")
    
    # Parse OptiTrack objects
    logger.info("Parsing OptiTrack objects...")
    objects = parse_optitrack_objects(args.optitrack_csv)
    
    if not objects:
        logger.error("No rigid body objects found in the OptiTrack CSV file")
        sys.exit(1)
    
    logger.info(f"Found {len(objects)} objects: {list(objects.keys())}")
    
    # Check if reference object exists
    if args.reference_object not in objects:
        logger.error(f"Reference object '{args.reference_object}' not found in the data")
        logger.error(f"Available objects: {list(objects.keys())}")
        sys.exit(1)
    
    # Load position data
    logger.info("Loading position data...")
    df = load_optitrack_positions(args.optitrack_csv, objects, unit_conversion)
    logger.info(f"Loaded {len(df)} frames of data")
    
    # Calculate relative positions
    logger.info("Calculating relative positions...")
    rel_df = calculate_relative_positions(df, args.reference_object, list(objects.keys()))
    
    # Calculate position statistics
    logger.info("Calculating position statistics...")
    stats = calculate_position_statistics(rel_df, list(objects.keys()), args.reference_object)
    
    # Apply gantry transformation if alignment file is provided
    gantry_stats = None
    if args.alignment_json:
        logger.info("Loading alignment parameters...")
        alignment_params = load_alignment_parameters(args.alignment_json)
        
        logger.info("Transforming to gantry coordinates...")
        rel_df = transform_to_gantry_coordinates(rel_df, alignment_params, list(objects.keys()))
        
        logger.info("Calculating gantry relative positions...")
        rel_df = calculate_gantry_relative_positions(rel_df, args.reference_object, list(objects.keys()))
        
        logger.info("Calculating gantry position statistics...")
        gantry_stats = calculate_gantry_statistics(rel_df, list(objects.keys()), args.reference_object)
        
        # Merge gantry stats into main stats
        for obj_name in stats:
            if obj_name in gantry_stats:
                stats[obj_name].update(gantry_stats[obj_name])
    
    # Print summary to console
    print_analysis_summary(stats, args.reference_object, args.alignment_json is not None, length_units)
    
    # Save results
    if args.output_csv:
        logger.info(f"Saving results to CSV: {args.output_csv}")
        rel_df.to_csv(args.output_csv, index=False)
    
    if args.output_json:
        logger.info(f"Saving position statistics to JSON: {args.output_json}")
        with open(args.output_json, 'w') as f:
            json.dump(stats, f, indent=2)
    
    logger.info("Analysis complete!")


if __name__ == "__main__":
    main() 