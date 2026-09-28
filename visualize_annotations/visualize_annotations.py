import argparse
import csv
import numbers
import signal
import time
from collections import defaultdict
from difflib import SequenceMatcher
from pathlib import Path

import cv2
import numpy as np
import pandas as pd
from defaultlist import defaultlist

import node_config
from FileVideoReader import FileVideoReader
from utils import draw_centered_text, BBox, resize_image_asp_ratio



def parse_optitrack_headers(input_csv, ignore_object_markers=True, include_unlabeled_markers=False):
    """Parse OptiTrack CSV headers to detect objects and their XYZ columns."""
    objects = defaultdict(dict)
    metadata = {}
    
    with open(input_csv, 'r') as infile:
        reader = csv.reader(infile)
        
        # Read the header rows
        header_rows = []
        for i in range(7):
            header_rows.append(next(reader))
        
        # Extract metadata from the first row
        metadata_row = header_rows[0]
        for i in range(0, len(metadata_row) - 1, 2):
            if i + 1 < len(metadata_row):
                key = metadata_row[i].strip()
                value = metadata_row[i + 1].strip()
                if key and value:
                    metadata[key] = value
        
        # Get object names from row 4 (index 3) and their types from row 3 (index 2)
        names_row = header_rows[3]
        types_row = header_rows[2]
        components_row = header_rows[5]
        xyz_row = header_rows[6]
        
        # Parse column information
        for col_idx in range(len(xyz_row)):
            if col_idx < 2:  # Skip Frame and Time columns
                continue
                
            col_type = types_row[col_idx] if col_idx < len(types_row) else ""
            col_name = names_row[col_idx] if col_idx < len(names_row) else ""
            col_component = components_row[col_idx] if col_idx < len(components_row) else ""
            col_xyz = xyz_row[col_idx] if col_idx < len(xyz_row) else ""
            
            # Only process Position columns, skip Rotation columns
            if col_component == "Position" and col_xyz in ["X", "Y", "Z"]:
                # Handle different types of markers based on user preferences
                if ":Marker" in col_name:
                    # This is an object marker (e.g., "Grua:Marker1")
                    if ignore_object_markers:
                        continue
                    obj_name = col_name  # Keep full name for object markers
                elif col_name.startswith("Unlabeled "):
                    # This is an unlabeled marker (e.g., "Unlabeled 1424")
                    if not include_unlabeled_markers:
                        continue
                    obj_name = col_name  # Keep full name for unlabeled markers
                else:
                    # This is a regular rigid body object
                    obj_name = col_name.split(':')[0] if ':' in col_name else col_name
                
                # Store the column index for this coordinate
                if col_xyz == "X":
                    if "x_col" not in objects[obj_name]:
                        objects[obj_name]["x_col"] = col_idx
                elif col_xyz == "Y":
                    if "y_col" not in objects[obj_name]:
                        objects[obj_name]["y_col"] = col_idx
                elif col_xyz == "Z":
                    if "z_col" not in objects[obj_name]:
                        objects[obj_name]["z_col"] = col_idx
                
                objects[obj_name]["type"] = col_type
    
    # Filter to only include objects that have all XYZ coordinates
    complete_objects = {name: info for name, info in objects.items() 
                       if "x_col" in info and "y_col" in info and "z_col" in info}
    
    return complete_objects, metadata


def get_unit_conversion_factor(length_units):
    """Get conversion factor from OptiTrack units to meters."""
    # Define conversion factors to meters
    unit_conversion_map = {
        "Millimeters": 0.001,
        "Centimeters": 0.01,
        "Meters": 1.0,
        "Inches": 0.0254,
        "Feet": 0.3048
    }
    
    # Default to centimeters if not specified or unknown
    if not length_units or length_units not in unit_conversion_map:
        print(f"Warning: Unknown length unit '{length_units}'. Using default conversion factor (0.01, assuming centimeters).")
        return 0.01
    
    return unit_conversion_map[length_units]


def load_optitrack_annotations(input_csv, selected_objects=None, user_unit_conversion=None, 
                             ignore_missing_data=True, video_fps=None, 
                             show_object_markers=False, show_unlabeled_markers=False):
    """Load OptiTrack CSV and convert to annotation format compatible with MOT."""
    # Parse headers to get object information and metadata
    objects, metadata = parse_optitrack_headers(input_csv, 
                                               ignore_object_markers=not show_object_markers,
                                               include_unlabeled_markers=show_unlabeled_markers)
    
    # Get unit conversion factor based on header or user override
    length_units = metadata.get("Length Units", "")
    unit_conversion = user_unit_conversion if user_unit_conversion is not None else get_unit_conversion_factor(length_units)
    optitrack_fps = float(metadata.get("Export Frame Rate", 120.0))  # OptiTrack commonly uses 120 Hz
    
    print(f"Detected length units: {length_units or 'Unknown'}")
    print(f"Using conversion factor: {unit_conversion} (to convert to meters)")
    print(f"OptiTrack frame rate: {optitrack_fps} Hz")
    
    # Handle frame rate synchronization with video
    frame_rate_ratio = 1.0
    sync_strategy = "direct"  # direct, interpolate, or downsample
    frame_skip = 1
    
    if video_fps is not None:
        print(f"Video frame rate: {video_fps} fps")
        frame_rate_ratio = optitrack_fps / video_fps
        
        if abs(frame_rate_ratio - 1.0) > 0.01:  # Not approximately equal
            print(f"Frame rate mismatch detected:")
            print(f"  OptiTrack: {optitrack_fps} Hz")
            print(f"  Video: {video_fps} fps")
            print(f"  Ratio: {frame_rate_ratio:.2f}")
            
            if frame_rate_ratio > 1.0:
                # OptiTrack faster than video - downsample OptiTrack
                if abs(frame_rate_ratio - round(frame_rate_ratio)) < 0.01:
                    sync_strategy = "downsample"
                    frame_skip = int(round(frame_rate_ratio))
                    print(f"  Strategy: Downsampling OptiTrack (keeping every {frame_skip} frames)")
                else:
                    sync_strategy = "interpolate"
                    print(f"  Strategy: Time-based interpolation")
            else:
                # Video faster than OptiTrack - interpolate
                sync_strategy = "interpolate"
                print(f"  Strategy: Time-based interpolation")
        else:
            print(f"Frame rates are approximately matched ({optitrack_fps:.1f} Hz ≈ {video_fps:.1f} fps)")
    else:
        print(f"No video frame rate provided - using OptiTrack timing directly")
    
    # Filter objects if specific ones are selected
    if selected_objects:
        print("\nDetected objects in the CSV file:")
        for obj_name, info in objects.items():
            print(f"  '{obj_name}' (Type: {info['type']})")

        filtered_objects = {}
        for obj_name in selected_objects:
            if obj_name in objects:
                filtered_objects[obj_name] = objects[obj_name]
            else:
                print(f"Warning: Selected object '{obj_name}' not found in the CSV file.")
        objects = filtered_objects

    if not objects:
        print("Error: No valid objects found with XYZ coordinates.")
        return defaultlist(list), 0, 0
    
    # Assign IDs to objects
    for i, obj_name in enumerate(objects.keys(), 1):
        objects[obj_name]["id"] = i
        objects[obj_name]["name"] = obj_name
    
    # Print selected objects and their IDs
    print("\nSelected objects and assigned IDs:")
    for obj_name, info in objects.items():
        print(f"  {obj_name} (Type: {info['type']}): ID {info['id']}")
    
    # Load data and convert to annotations
    annots_by_frame = defaultlist(list)
    missing_data_counts = defaultdict(int)
    max_frame = 0
    
    # For interpolation strategy, we'll store all OptiTrack data first
    optitrack_data = []
    
    with open(input_csv, 'r') as infile:
        reader = csv.reader(infile)
        
        # Skip the header lines
        for _ in range(7):
            next(reader)
        
        for row in reader:
            try:
                optitrack_frame = int(row[0])
                optitrack_time = float(row[1])
                
                # Apply downsampling strategy if needed
                if sync_strategy == "downsample":
                    if optitrack_frame % frame_skip != 0:
                        continue
                
                # Calculate corresponding video frame
                if sync_strategy == "downsample":
                    video_frame = optitrack_frame // frame_skip
                elif sync_strategy == "interpolate" and video_fps is not None:
                    # Map OptiTrack time to video frame
                    video_frame = int(optitrack_time * video_fps)
                else:
                    # Direct mapping
                    video_frame = optitrack_frame
                
                max_frame = max(max_frame, video_frame)
                
                # Process each object
                frame_data = {'frame': video_frame, 'time': optitrack_time, 'objects': {}}
                
                for obj_name, info in objects.items():
                    try:
                        x = float(row[info["x_col"]]) * unit_conversion
                        y = float(row[info["y_col"]]) * unit_conversion
                        z = float(row[info["z_col"]]) * unit_conversion
                        
                        frame_data['objects'][obj_name] = {'x': x, 'y': y, 'z': z}
                        
                        # Create annotation in MOT format
                        annot = {
                            'frame': video_frame,
                            'id': obj_name,  # Use object name as ID for better readability
                            'bb_left': 0,
                            'bb_top': 0,
                            'bb_width': 0,
                            'bb_height': 0,
                            'conf': 1.0,
                            'x': x,
                            'y': y,
                            'z': z
                        }
                        
                        if sync_strategy == "interpolate":
                            # Store for later interpolation
                            optitrack_data.append((optitrack_time, video_frame, obj_name, annot))
                        else:
                            # Add directly
                            annots_by_frame[video_frame].append(annot)
                        
                    except (ValueError, IndexError) as e:
                        if not ignore_missing_data:
                            print(f"Error processing {obj_name} in frame {video_frame}: {e}")
                            raise e
                        else:
                            missing_data_counts[obj_name] += 1
                            
            except (ValueError, IndexError) as e:
                if not ignore_missing_data:
                    print(f"Error processing row: {row}")
                    raise e
    
    # Handle interpolation if needed
    if sync_strategy == "interpolate" and optitrack_data:
        print(f"Performing time-based interpolation for {len(optitrack_data)} data points...")
        
        # Group by object for interpolation
        object_data = defaultdict(list)
        for time, frame, obj_name, annot in optitrack_data:
            object_data[obj_name].append((time, frame, annot))
        
        # For each object, interpolate missing frames
        for obj_name, data_points in object_data.items():
            data_points.sort(key=lambda x: x[0])  # Sort by time
            
            # Add all existing data points
            for time, frame, annot in data_points:
                annots_by_frame[frame].append(annot)
            
            # Simple interpolation: for now, just use the data as-is
            # Could add more sophisticated interpolation here if needed
    
    # Print missing data counts
    if missing_data_counts:
        print("\nMissing data counts for each object:")
        for obj_name, count in missing_data_counts.items():
            print(f"  {obj_name}: {count} missing measurements")
    
    return annots_by_frame, max_frame, len(objects)


def load_ground_truth_annotations(input_csv, selected_objects=None, video_fps=None, 
                                 ignore_missing_data=True, unit_conversion=0.001,
                                 interpolate_missing=True):
    """Load ground truth CSV and convert to annotation format compatible with MOT.
    
    Expected format:
    time,Grua.X,Grua.Y,Grua.Z,UWB_tag.X,UWB_tag.Y,UWB_tag.Z,FTM_tag.X,FTM_tag.Y,FTM_tag.Z,Feet.X,Feet.Y,Feet.Z
    """
    print(f"Loading ground truth annotations from: {input_csv}")
    print(f"Using unit conversion factor: {unit_conversion} (to convert to meters)")
    print(f"Interpolation enabled: {interpolate_missing}")
    
    # Load the CSV file
    try:
        df = pd.read_csv(input_csv)
    except Exception as e:
        print(f"Error reading CSV file: {e}")
        return defaultlist(list), 0, 0
    
    # Parse the column headers to identify objects and their XYZ coordinates
    objects = {}
    for col in df.columns:
        if col == 'time':
            continue
        
        # Expected format: ObjectName.X, ObjectName.Y, ObjectName.Z
        if '.' in col:
            obj_name, coord = col.split('.', 1)
            if coord in ['X', 'Y', 'Z']:
                if obj_name not in objects:
                    objects[obj_name] = {}
                objects[obj_name][coord.lower() + '_col'] = col
    
    # Filter to only include objects that have all XYZ coordinates
    complete_objects = {}
    for obj_name, coords in objects.items():
        if 'x_col' in coords and 'y_col' in coords and 'z_col' in coords:
            complete_objects[obj_name] = coords
    
    if not complete_objects:
        print("Error: No valid objects found with complete XYZ coordinates.")
        return defaultlist(list), 0, 0
    
    # Filter objects if specific ones are selected
    if selected_objects:
        print("\nDetected objects in the CSV file:")
        for obj_name in complete_objects.keys():
            print(f"  '{obj_name}'")

        filtered_objects = {}
        for obj_name in selected_objects:
            if obj_name in complete_objects:
                filtered_objects[obj_name] = complete_objects[obj_name]
            else:
                print(f"Warning: Selected object '{obj_name}' not found in the CSV file.")
        complete_objects = filtered_objects

    if not complete_objects:
        print("Error: No selected objects found with complete XYZ coordinates.")
        return defaultlist(list), 0, 0
    
    # Assign IDs to objects
    for i, obj_name in enumerate(complete_objects.keys(), 1):
        complete_objects[obj_name]["id"] = i
        complete_objects[obj_name]["name"] = obj_name
    
    # Print selected objects and their IDs
    print("\nSelected objects and assigned IDs:")
    for obj_name, info in complete_objects.items():
        print(f"  {obj_name}: ID {info['id']}")
    
    # Convert timestamps to frame numbers and store raw data points
    raw_data_points = []
    missing_data_counts = defaultdict(int)
    
    # First, collect all raw data points
    if video_fps is not None:
        print(f"Video frame rate: {video_fps} fps - using time-based frame mapping")
        
        # Get the first timestamp to use as reference
        first_time = df['time'].iloc[0]
        
        for _, row in df.iterrows():
            try:
                timestamp = row['time']
                # Calculate frame number based on time offset and video FPS
                time_offset = timestamp - first_time
                frame_number = int(time_offset * video_fps)
                
                # Store raw data for this frame
                frame_data = {'frame': frame_number, 'time': timestamp, 'objects': {}}
                
                # Process each object
                for obj_name, info in complete_objects.items():
                    try:
                        x = float(row[info["x_col"]]) * unit_conversion
                        y = float(row[info["y_col"]]) * unit_conversion  
                        z = float(row[info["z_col"]]) * unit_conversion
                        
                        frame_data['objects'][obj_name] = {'x': x, 'y': y, 'z': z}
                        
                    except (ValueError, KeyError) as e:
                        if not ignore_missing_data:
                            print(f"Error processing {obj_name} at time {timestamp}: {e}")
                            raise e
                        else:
                            missing_data_counts[obj_name] += 1
                
                # Only add if we have at least one object with complete data
                if frame_data['objects']:
                    raw_data_points.append(frame_data)
                        
            except (ValueError, KeyError) as e:
                if not ignore_missing_data:
                    print(f"Error processing row with timestamp {row.get('time', 'unknown')}: {e}")
                    raise e
    else:
        # If no video FPS, treat each row as a sequential frame
        print("No video frame rate provided - treating each row as sequential frame")
        
        for frame_number, (_, row) in enumerate(df.iterrows()):
            frame_data = {'frame': frame_number, 'objects': {}}
            
            # Process each object
            for obj_name, info in complete_objects.items():
                try:
                    x = float(row[info["x_col"]]) * unit_conversion
                    y = float(row[info["y_col"]]) * unit_conversion  
                    z = float(row[info["z_col"]]) * unit_conversion
                    
                    frame_data['objects'][obj_name] = {'x': x, 'y': y, 'z': z}
                    
                except (ValueError, KeyError) as e:
                    if not ignore_missing_data:
                        print(f"Error processing {obj_name} in frame {frame_number}: {e}")
                        raise e
                    else:
                        missing_data_counts[obj_name] += 1
            
            # Only add if we have at least one object with complete data
            if frame_data['objects']:
                raw_data_points.append(frame_data)
    
    # Sort raw data points by frame number
    raw_data_points.sort(key=lambda x: x['frame'])
    
    if not raw_data_points:
        print("Error: No valid data points found.")
        return defaultlist(list), 0, 0
    
    # Determine frame range
    min_frame = raw_data_points[0]['frame']
    max_frame = raw_data_points[-1]['frame']
    
    print(f"Raw data points: {len(raw_data_points)} frames from {min_frame} to {max_frame}")
    
    # Create annotations with interpolation if requested
    annots_by_frame = defaultlist(list)
    
    if interpolate_missing and len(raw_data_points) > 1:
        print("Interpolating missing frames...")
        
        # For each object, interpolate between data points
        for obj_name in complete_objects.keys():
            # Extract time series for this object
            obj_frames = []
            obj_positions = []
            
            for data_point in raw_data_points:
                if obj_name in data_point['objects']:
                    obj_frames.append(data_point['frame'])
                    pos = data_point['objects'][obj_name]
                    obj_positions.append([pos['x'], pos['y'], pos['z']])
            
            if len(obj_frames) < 2:
                # Not enough points to interpolate, just use available data
                for i, frame_num in enumerate(obj_frames):
                    pos = obj_positions[i]
                    annot = {
                        'frame': frame_num,
                        'id': obj_name,
                        'bb_left': 0, 'bb_top': 0, 'bb_width': 0, 'bb_height': 0,
                        'conf': 1.0,
                        'x': pos[0], 'y': pos[1], 'z': pos[2]
                    }
                    annots_by_frame[frame_num].append(annot)
                continue
            
            # Interpolate for all frames between min and max
            obj_frames = np.array(obj_frames)
            obj_positions = np.array(obj_positions)
            
            for frame_num in range(min_frame, max_frame + 1):
                # Linear interpolation
                if frame_num <= obj_frames[0]:
                    # Before first point, use first position
                    pos = obj_positions[0]
                elif frame_num >= obj_frames[-1]:
                    # After last point, use last position
                    pos = obj_positions[-1]
                else:
                    # Interpolate between points for each coordinate separately
                    x_interp = np.interp(frame_num, obj_frames, obj_positions[:, 0])
                    y_interp = np.interp(frame_num, obj_frames, obj_positions[:, 1])
                    z_interp = np.interp(frame_num, obj_frames, obj_positions[:, 2])
                    pos = [x_interp, y_interp, z_interp]
                
                annot = {
                    'frame': frame_num,
                    'id': obj_name,
                    'bb_left': 0, 'bb_top': 0, 'bb_width': 0, 'bb_height': 0,
                    'conf': 1.0,
                    'x': float(pos[0]), 'y': float(pos[1]), 'z': float(pos[2])
                }
                annots_by_frame[frame_num].append(annot)
    
    else:
        # No interpolation, just use raw data points
        for data_point in raw_data_points:
            frame_num = data_point['frame']
            for obj_name, pos in data_point['objects'].items():
                annot = {
                    'frame': frame_num,
                    'id': obj_name,
                    'bb_left': 0, 'bb_top': 0, 'bb_width': 0, 'bb_height': 0,
                    'conf': 1.0,
                    'x': pos['x'], 'y': pos['y'], 'z': pos['z']
                }
                annots_by_frame[frame_num].append(annot)
    
    # Print missing data counts
    if missing_data_counts:
        print("\nMissing data counts for each object:")
        for obj_name, count in missing_data_counts.items():
            print(f"  {obj_name}: {count} missing measurements")
    
    return annots_by_frame, max_frame, len(complete_objects)


def main():
    parser = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--mot_file', help='CSV file in MOT15 format with the annotations', required=False)
    parser.add_argument('--optitrack_file', help='OptiTrack CSV file with 3D position data', required=False)
    parser.add_argument('--ground_truth_file', help='Ground truth CSV file with time and XYZ coordinates (format: time,Object.X,Object.Y,Object.Z)', required=False)
    parser.add_argument('--optitrack_objects', nargs='+', help='Specific OptiTrack objects to visualize (omit to include all)', required=False)
    parser.add_argument('--ground_truth_objects', nargs='+', help='Specific ground truth objects to visualize (omit to include all)', required=False)
    parser.add_argument('--ground_truth_unit_conversion', type=float, help='Ground truth unit conversion factor to meters (default: 0.001 for millimeters)', default=0.001, required=False)
    parser.add_argument('--interpolate_ground_truth', help='Interpolate missing frames in ground truth data', default=True, action='store_true')
    parser.add_argument('--no_interpolate_ground_truth', help='Disable interpolation of missing frames in ground truth data', dest='interpolate_ground_truth', action='store_false')
    parser.add_argument('--optitrack_unit_conversion', type=float, help='Override OptiTrack unit conversion factor to meters', required=False)
    parser.add_argument('--frame_offset', help='Offset in the number of frames in the MOT file annotations. Usually 1.',
                        type=int, default=1)
    parser.add_argument('--video_file', help='Input video file to visualize', required=True)
    parser.add_argument('--config_dir', help="Scenario config dir. Contains the Node*.json files.",
                        required=False)
    parser.add_argument('--max_v_width', help='Maximum video window width', type=int, default=1024)
    parser.add_argument('--max_v_height', help='Maximum video window height', type=int, default=1024)
    parser.add_argument('--write_video', help='Save the output to disk. The video name is generated automatically.',
                        default=False, action='store_true')
    parser.add_argument('--show_floor_points', help='Shows a mesh of points in the floor to check the calibration of the camera.',
                        default=False, action='store_true')
    parser.add_argument('--floor_points_range', help='Defines the floor points to show. Format: "xmin:step:xmax,ymin:step:ymax"',
                        default=None, type=str)
    parser.add_argument('--show_calibration_points', help='Shows the original points used for the calibration of the camera.',
                        default=False, action='store_true')
    parser.add_argument('--show_object_markers', help='Shows object markers as small circles (markers with ":Marker" in name).',
                        default=False, action='store_true')
    parser.add_argument('--show_unlabeled_markers', help='Shows unlabeled markers as small crosses (markers named "Unlabeled {number}").',
                        default=False, action='store_true')
    parser.add_argument('--infer_bbox', help='Does not use the BBox in the annotations. Marks the feet as a square.',
                        default=False, action='store_true')
    parser.add_argument('--infer_pos', help='Infers the position from the BBox in the annotations.',
                        default=False, action='store_true')
    parser.add_argument('--node_name', help="Specify the node name to use.",
                        required=False)
    args = parser.parse_args()

    # Validate input arguments
    input_files = [args.mot_file, args.optitrack_file, args.ground_truth_file]
    provided_files = [f for f in input_files if f is not None]
    
    if len(provided_files) == 0:
        parser.error("One of --mot_file, --optitrack_file, or --ground_truth_file must be provided")
    if len(provided_files) > 1:
        parser.error("Cannot use multiple annotation files at the same time")

    # Read the video file first to get FPS for OptiTrack synchronization
    video_reader = FileVideoReader(args.video_file)
    video_reader.start()
    total_video_frames = video_reader.total_video_frames
    video_fps = video_reader.video_fps
    print(f'Detected {video_fps} FPS in the input video.')
    print(f'Total {total_video_frames} frames in the input video.')

    # Load annotations
    if args.optitrack_file:
        print(f"\nLoading OptiTrack annotations from: {args.optitrack_file}")
        annots_by_frame, max_frame, num_objects = load_optitrack_annotations(
            args.optitrack_file,
            selected_objects=args.optitrack_objects,
            user_unit_conversion=args.optitrack_unit_conversion,
            ignore_missing_data=True,
            video_fps=video_fps,  # Pass video FPS for frame rate synchronization
            show_object_markers=args.show_object_markers,
            show_unlabeled_markers=args.show_unlabeled_markers
        )
        frame_offset = 0
        frame_offset_2 = 0
        print(f'\nOptiTrack annotations loaded: {max_frame + 1} synchronized frames with {num_objects} objects')
        annotation_file_name = Path(args.optitrack_file).name
        
        # For OptiTrack data, automatically enable infer_bbox mode since we have 3D positions
        args.infer_bbox = True
        print("Automatically enabled --infer_bbox mode for OptiTrack 3D data")
        
    elif args.ground_truth_file:
        print(f"\nLoading ground truth annotations from: {args.ground_truth_file}")
        annots_by_frame, max_frame, num_objects = load_ground_truth_annotations(
            args.ground_truth_file,
            selected_objects=args.ground_truth_objects,
            video_fps=video_fps,
            ignore_missing_data=True,
                         unit_conversion=args.ground_truth_unit_conversion,
             interpolate_missing=args.interpolate_ground_truth
        )
        frame_offset = 0
        frame_offset_2 = 0
        print(f'\nGround truth annotations loaded: {max_frame + 1} synchronized frames with {num_objects} objects')
        annotation_file_name = Path(args.ground_truth_file).name
        
        # For ground truth data, automatically enable infer_bbox mode since we have 3D positions
        args.infer_bbox = True
        print("Automatically enabled --infer_bbox mode for ground truth 3D data")
        
    elif args.mot_file:
        # Read mot_file
        mot_df = pd.read_csv(args.mot_file, sep=',', header=None,
                             names=['frame', 'id', 'bb_left', 'bb_top', 'bb_width', 'bb_height', 'conf', 'x', 'y', 'z'])
        print(f'Annotation file with {mot_df.frame.max()} frames and {mot_df.id.unique().size} identities')
        print(f'Frame indexes from {mot_df["frame"].min()} to {mot_df["frame"].max()}')
        if args.frame_offset > mot_df["frame"].min():
            print(f'WARNING: Frame offset is greater than the minimum frame index in the annotation file.')
            frame_offset = mot_df["frame"].min()
            frame_offset_2 = args.frame_offset - frame_offset
            print(f'Frame offset adjusted to {frame_offset} and {frame_offset_2} frames.')
        else:
            frame_offset = args.frame_offset
            frame_offset_2 = 0
        annots_by_frame = defaultlist(list)
        for reg in mot_df.to_dict('records'):
            annots_by_frame[reg['frame'] - frame_offset].append(reg)
        assert len(annots_by_frame) == mot_df.frame.max() - frame_offset + 1
        annotation_file_name = Path(args.mot_file).name
    else:
        annots_by_frame = defaultlist(list)
        frame_offset = args.frame_offset
        frame_offset_2 = 0
        annotation_file_name = "no_annotations"

    stop_program = False

    def signal_handler(sig, frame):
        print("Signal " + str(sig) + " received. Exiting.")
        nonlocal stop_program
        stop_program = True

    signal.signal(signal.SIGINT, signal_handler)
    # signal.signal(signal.SIGTERM, signal_handler)

    node_cfg = None
    if args.config_dir:
        config_dir = Path(args.config_dir)
        assert config_dir.exists()
        assert config_dir.is_dir()
        all_node_names = node_config.list_all_node_configs(str(config_dir))
        if args.node_name:
            assert args.node_name in all_node_names
            node_cfg = node_config.NodeConfig(str(config_dir / ("Node" + args.node_name + ".json")))
        else:
            # Search the most similar node name to the video file name
            video_file_name = Path(args.video_file).stem
            node_names_simil = [SequenceMatcher(None, video_file_name.lower(), n.lower()).ratio() for n in all_node_names]
            if max(node_names_simil) == 0:
                print(f'No matching node name found for {video_file_name}.')
            else:
                node_name = all_node_names[np.argmax(node_names_simil)]
                node_cfg = node_config.NodeConfig(str(config_dir / ("Node" + node_name + ".json")))
                print(f'Matching node name: {node_cfg.name}')
                assert node_name == node_cfg.name

    # Initialize GUI
    video_window_name = Path(args.video_file).name
    cv2.namedWindow(video_window_name)
    windowNames = [video_window_name]

    if args.show_floor_points and node_cfg:
        map_poss = getattr(node_cfg, 'map_pos', None)
        if args.floor_points_range is not None:
            # Parse the string with format "xmin:step:xmax,ymin:step:ymax"
            split_x, split_y = args.floor_points_range.split(',')
            min_x, step_x, max_x = np.array(split_x.split(':'), dtype=float).tolist()
            min_y, step_y, max_y = np.array(split_y.split(':'), dtype=float).tolist()
            print(
                f'Parsed the floor points range "{args.floor_points_range}" to ({min_x}:{step_x}:{max_x}), ({min_y}:{step_y}:{max_y})')
            floor_points_range_x = np.arange(min_x, max_x + step_x / 2, step_x)
            floor_points_range_y = np.arange(min_y, max_y + step_y / 2, step_y)
        elif map_poss is not None:
            # range_x = np.sort(np.unique(map_poss[:, 0]))
            # range_y = np.sort(np.unique(map_poss[:, 1]))
            min_x = map_poss.min(axis=0)[0]
            max_x = map_poss.max(axis=0)[0]
            min_y = map_poss.min(axis=0)[1]
            max_y = map_poss.max(axis=0)[1]
            step_x = np.diff(np.sort(np.unique(map_poss[:, 0])))
            # step_x = step_x[step_x >= (max_x-min_x)/20].min()
            step_x = step_x[step_x >= 0.5].min()
            step_y = np.diff(np.sort(np.unique(map_poss[:, 1])))
            # step_y = step_y[step_y >= (max_y-min_y)/20].min()
            step_y = step_y[step_y >= 0.5].min()
            floor_points_range_x = np.arange(min_x, max_x + step_x / 2, step_x)
            floor_points_range_y = np.arange(min_y, max_y + step_y / 2, step_y)
        else:
            min_x, max_x, step_x = 0, 10, 0.5
            min_y, max_y, step_y = 0, 10, 0.5
            floor_points_range_x = np.arange(min_x, max_x + step_x / 2, step_x)
            floor_points_range_y = np.arange(min_y, max_y + step_y / 2, step_y)


    colorMap = {}
    def getColorForTrack(track_id):
        if track_id not in colorMap:
            new_color = cv2.cvtColor(np.array([[[(len(colorMap) * 1234567) % 256, 255, 128 + (len(colorMap) * 41) % 128]]], dtype=np.uint8),
                                 cv2.COLOR_HSV2BGR).squeeze()
            colorMap[track_id] = new_color.tolist()
        return colorMap[track_id]


    # Print the GUI key mapping
    print("""GUI key mapping:
     - 'q' or escape: Quit
     - ' ' (space): play/pause
     - 'n' and 'p': jump to next/previous frames ( 0.5 s)
     - 's': go to start
     - 'e': go to end
     - '.' and ',': jump to next/previous frame
     - ':' and ';': jump to next/previous frames ( 5 s)
     - 'w': Write a new video or stop writing the video.
    """)


    videoWriter = None

    first_frame = 0
    last_frame = max(len(annots_by_frame) - 1, video_reader.total_video_frames-1)

    rendered_frames = 0
    start_time = time.monotonic()

    player_status = "write_video" if args.write_video else "play"
    curr_frame = 0
    play_start_time = start_time
    play_start_frame = first_frame
    last_frame_rendered = -1

    while not stop_program:
        now = time.monotonic()
        render_images = last_frame_rendered != curr_frame

        if rendered_frames == 0:
            render_images = True

        if render_images:
            # Seek and read the frame if needed
            if last_frame_rendered != curr_frame:
                new_video_frame = video_reader.read(curr_frame)
                if new_video_frame is None:
                    print(f'Frame {curr_frame} not available')
                else:
                    video_frame = new_video_frame




            # Plot annotations
            for annot in annots_by_frame[curr_frame - frame_offset_2]:
                track_id = annot['id']
                track_label = str(int(track_id) if isinstance(track_id, numbers.Number) and track_id == round(track_id) else track_id)
                color = getColorForTrack(track_id)
                pos_x, pos_y, pos_z = annot['x'], annot['y'], annot['z']

                # Check if this is a marker (object marker or unlabeled marker)
                is_object_marker = ":Marker" in str(track_id)
                is_unlabeled_marker = str(track_id).startswith("Unlabeled ")
                
                if is_object_marker or is_unlabeled_marker:
                    # Handle markers - draw directly on video if we have camera calibration
                    if node_cfg:
                        video_pos = node_cfg.map_coords_to_img_pos((pos_x, pos_y, pos_z))
                        img_x, img_y = int(video_pos[0]), int(video_pos[1])
                        
                        # Check if position is within video frame bounds
                        if 0 <= img_x < video_frame.shape[1] and 0 <= img_y < video_frame.shape[0]:
                            if is_object_marker:
                                # Draw object markers as small filled circles
                                cv2.circle(video_frame, (img_x, img_y), 3, color, -1)
                                cv2.circle(video_frame, (img_x, img_y), 4, (255, 255, 255), 1)  # White border
                            elif is_unlabeled_marker:
                                # Draw unlabeled markers as small crosses (x-mark)
                                cross_size = 4
                                cv2.line(video_frame, (img_x - cross_size, img_y - cross_size), (img_x + cross_size, img_y + cross_size), color, 2)
                                cv2.line(video_frame, (img_x - cross_size, img_y + cross_size), (img_x + cross_size, img_y - cross_size), color, 2)
                else:
                    # Handle regular rigid body objects
                    if args.infer_bbox and node_cfg:
                        video_pos = node_cfg.map_coords_to_img_pos((pos_x, pos_y, pos_z))
                        video_bbox = BBox(xywh=(video_pos[0]-20, video_pos[1]-20, 40, 40),
                                          img_shape=video_frame.shape)
                        video_bbox.plot(video_frame, color_bgr=color)
                    else:
                        video_bbox = BBox(xywh=(annot['bb_left'], annot['bb_top'], annot['bb_width'], annot['bb_height']),
                                          img_shape=video_frame.shape)
                        video_bbox.plot(video_frame, color_bgr=color)

            if any(np.array(video_frame.shape[:2]) > (args.max_v_height, args.max_v_width)):
                video_frame_show = resize_image_asp_ratio(video_frame, maxwidth=args.max_v_width,
                                                         maxheight=args.max_v_height)
            else:
                video_frame_show = video_frame

            if args.show_floor_points and node_cfg:
                for x in floor_points_range_x:
                    for y in floor_points_range_y:
                        img_x, img_y = node_cfg.map_coords_to_img_pos((x, y), img_dims=video_frame_show.shape[:2][::-1])
                        # Plot a cross in img_x, img_y
                        cv2.line(video_frame_show, (int(img_x)-3, int(img_y)), (int(img_x)+3, int(img_y)), (0, 0, 255), 1)
                        cv2.line(video_frame_show, (int(img_x), int(img_y)-3), (int(img_x), int(img_y)+3), (0, 0, 255), 1)
            if args.show_calibration_points and node_cfg:
                map_poss = getattr(node_cfg, 'map_pos', None)
                if map_poss is None:
                    min_x, max_x, step_x = 0, 10, 0.5
                    min_y, max_y, step_y = 0, 10, 0.5
                    range_x = np.arange(min_x, max_x + step_x / 2, step_x)
                    range_y = np.arange(min_y, max_y + step_y / 2, step_y)
                    map_poss = []
                    for x in range_x:
                        for y in range_y:
                            map_poss.append((x, y))
                    map_poss = np.array(map_poss)
                if map_poss.shape[1] == 2:
                    map_poss = np.hstack((map_poss, np.zeros((map_poss.shape[0], 1))))
                for x, y, z in map_poss:
                    img_x, img_y = node_cfg.map_coords_to_img_pos((x, y, z), img_dims=video_frame_show.shape[:2][::-1])
                    # Plot a cross in img_x, img_y
                    cv2.line(video_frame_show, (int(img_x)-3, int(img_y)), (int(img_x)+3, int(img_y)), (0, 0, 255), 1)
                    cv2.line(video_frame_show, (int(img_x), int(img_y)-3), (int(img_x), int(img_y)+3), (0, 0, 255), 1)

            last_frame_rendered = curr_frame

            if player_status == "write_video":  # Write output video file
                out_image = video_frame_show
                if videoWriter is None:
                    videoFName = annotation_file_name + '_' + str(round(time.time())) + '.mp4'
                    print('Writing video', videoFName)
                    (h, w) = out_image.shape[:2]
                    fourcc = cv2.VideoWriter_fourcc(*'avc1')
                    videoWriter = cv2.VideoWriter(videoFName, fourcc, video_fps, (w, h), True)
                videoWriter.write(out_image)

            rendered_frames += 1
            wait_ms = 1  #max(round(1000 * ((rendered_frames / video_fps) - (now - play_start_time)) - 2), 1)
            #print(f'Refreshing window: {wait_ms}')

            # Show video window
            cv2.imshow(video_window_name, video_frame_show)

        else:
            wait_ms = max(round(1000 * ((rendered_frames / video_fps) - (now - play_start_time)) - 1), 1)
            #print(f'Waiting for refresh: {wait_ms}')

        windows_visible = [cv2.getWindowProperty(wn, cv2.WND_PROP_VISIBLE) for wn in windowNames]
        if any(np.array(windows_visible) <= 0):
            # Window closed
            break

        key = cv2.waitKey(wait_ms) & 0xFF
        if key == ord('q') or key == 27:  # q or escape
            break
        elif key == ord(' '):  # play/pause
            if player_status == "play":
                player_status = "stop"
            else:
                player_status = "play"
                play_start_time = now
                play_start_frame = curr_frame
                rendered_frames = 0
        elif key == ord('n'):  # jump +0.5 s
            player_status = "show_frame"
            curr_frame = min(curr_frame + int(video_fps/2), last_frame)
        elif key == ord('p'):  # jump -0.5 s
            player_status = "show_frame"
            curr_frame = max(curr_frame - int(video_fps/2), first_frame)
        elif key == ord(':'):  # jump +5 s
            player_status = "show_frame"
            curr_frame = min(curr_frame + int(5*video_fps), last_frame)
        elif key == ord(';'):  # jump -5 s
            player_status = "show_frame"
            curr_frame = max(curr_frame - int(5*video_fps), first_frame)
        elif key == ord('s'):   # go to start
            player_status = "show_frame"
            curr_frame = first_frame
        elif key == ord('e'):   # go to end
            player_status = "show_frame"
            curr_frame = last_frame
        elif key == ord('.'):   # next frame
            player_status = "show_frame"
            curr_frame = min(curr_frame + 1, last_frame)
        elif key == ord(','):   # previous frame
            player_status = "show_frame"
            curr_frame = max(curr_frame - 1, first_frame)
        elif key == ord('w'):   # write video
            if player_status == "write_video":
                player_status = "stop"
                if videoWriter:
                    print('Stopping video writer')
                    videoWriter.release()
                    videoWriter = None
            else:
                player_status = "write_video"
                rendered_frames = 0

        if player_status == "play":
            elapsed_time = now - play_start_time
            curr_frame = min(play_start_frame + int(elapsed_time * video_fps), last_frame)

        if player_status == "write_video":
            if curr_frame == last_frame:
                player_status = "stop"
                if videoWriter:
                    print('Stopping video writer with last frame')
                    videoWriter.release()
                    videoWriter = None
            elif rendered_frames != 0:
                curr_frame = min(curr_frame + 1, last_frame)

        if key != -1 & 0xFF:
            print(f"player_status: {player_status}. curr_frame: {curr_frame}")

    video_reader.stop()

    if videoWriter:
        videoWriter.release()

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
