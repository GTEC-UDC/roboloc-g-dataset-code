import csv
import argparse
from collections import defaultdict
import os

def parse_optitrack_headers(input_csv, ignore_object_markers=True):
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
                # Get the object name (before the colon if there is one)
                if ignore_object_markers and ":Marker" in col_name:
                    continue
                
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

def convert_optitrack_to_mot(input_csv, output_csv, selected_objects=None, user_unit_conversion=None, ignore_missing_data=False, output_frame_rate=None, ignore_unlabeled_objects=False):
    """Convert OptiTrack CSV to MOT format CSV with multiple object tracking."""
    # Parse headers to get object information and metadata
    objects, metadata = parse_optitrack_headers(input_csv)
    
    # Get unit conversion factor based on header or user override
    length_units = metadata.get("Length Units", "")
    unit_conversion = user_unit_conversion if user_unit_conversion is not None else get_unit_conversion_factor(length_units)
    csv_frame_rate = float(metadata.get("Export Frame Rate", None))
    
    print(f"Detected length units: {length_units or 'Unknown'}")
    print(f"Using conversion factor: {unit_conversion} (to convert to meters)")
    print(f"Input frame rate: {csv_frame_rate} Hz")
    frame_rate_change = 0
    if output_frame_rate is not None:
        print(f"Selected output frame rate: {output_frame_rate} Hz")
        if output_frame_rate <= 0:
            print(f"Error: Output frame rate must be greater than 0. Got {output_frame_rate} Hz.")
            exit(1)
        if output_frame_rate > csv_frame_rate:
            print(f"Error: Output frame rate must be less than or equal to the input frame rate.")
            exit(1)
        
        frame_rate_change = int(csv_frame_rate / output_frame_rate)
        if frame_rate_change != csv_frame_rate/output_frame_rate:
            print(f"Error: The output frame rate is not a multiple of the input frame rate. Still not supported.")
            exit(1)
        print(f"Only one frame per {frame_rate_change} input frames will be written to the output file to match the output frame rate")

    # Filter objects if specific ones are selected
    if selected_objects:
        # Print detected objects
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

    if ignore_unlabeled_objects:
        old_len = len(objects)
        objects = {obj_name: info for obj_name, info in objects.items() if "UNLABELED" not in obj_name.upper()}
        print(f"Ignoring {old_len - len(objects)} unlabeled objects")

    if not objects:
        print("Error: No valid objects found with XYZ coordinates.")
        return
    



    # Assign IDs to objects
    for i, obj_name in enumerate(objects.keys(), 1):
        objects[obj_name]["id"] = i
    
    # Print selected objects and their IDs
    print("\nSelected objects and assigned MOT IDs:")
    for obj_name, info in objects.items():
        print(f"  {obj_name} (Type: {info['type']}): ID {info['id']}")
    
    with open(input_csv, 'r') as infile, open(output_csv, 'w', newline='') as outfile:
        reader = csv.reader(infile)
        writer = csv.writer(outfile)
        
        # Skip the header lines
        for _ in range(7):
            next(reader)
        
        # Write the MOT format header
        #writer.writerow(['frame', 'id', 'bb_left', 'bb_top', 'bb_width', 'bb_height', 'conf', 'x', 'y', 'z'])
        
        missing_data_counts = defaultdict(int)
        skipped_frames = 0

        for row in reader:
            try:
                input_frame_number = int(row[0])
                time = float(row[1])
                if frame_rate_change > 0:
                    if input_frame_number % frame_rate_change != 0:
                        skipped_frames += 1
                        continue
                frame = input_frame_number // frame_rate_change
                
                # Process each object
                for obj_name, info in objects.items():
                    try:
                        x = float(row[info["x_col"]]) * unit_conversion
                        y = float(row[info["y_col"]]) * unit_conversion
                        z = float(row[info["z_col"]]) * unit_conversion
                        
                        # Use the assigned object ID
                        obj_id = info["id"]
                        
                        # Placeholder values for bounding box
                        bb_left = 0
                        bb_top = 0
                        bb_width = 0
                        bb_height = 0
                        conf = 1.0
                        
                        writer.writerow([frame, obj_id, bb_left, bb_top, bb_width, bb_height, conf, x, y, z])
                    except (ValueError, IndexError) as e:
                        if not ignore_missing_data:
                            print(f"Error processing {obj_name} in frame {frame}: {e}")
                            # Propagate the error
                            raise e
                        else:
                            #print(f"Ignoring missing data for {obj_name} in frame {frame}")
                            missing_data_counts[obj_name] += 1
            except ValueError as e:
                print(f"Error processing row:\n{row}")
                # Propagate the error
                raise e
        
        # Print missing data counts
        print("\nMissing data counts for each object:")
        for obj_name, count in missing_data_counts.items():
            print(f"  {obj_name}: {count} missing measurements")
        print(f"Skipped {skipped_frames} frames to match the output frame rate")
        print(f"Total input frames: {input_frame_number}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='Convert OptiTrack CSV to MOT format CSV.', formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('input_csv', type=str, help='Path to the input OptiTrack CSV file')
    parser.add_argument('output_csv', type=str, help='Path to the output MOT format CSV file')
    parser.add_argument('--objects', type=str, nargs='+', help='Specific objects to include (omit to include all)')
    parser.add_argument('--unit_conversion', type=float, help='Override the automatic unit conversion factor')
    parser.add_argument('--ignore_missing_data', default=False, help='Ignore missing measurements',action='store_true')
    parser.add_argument('--overwrite', default=False, help='Overwrite the output CSV file if it exists',action='store_true')
    parser.add_argument('--out_frame_rate', type=float, help='Frame rate of the output MOT file. If not provided, the frame rate of the input CSV file will be used.')
    parser.add_argument('--ignore_unlabeled_objects', default=False, help='Ignore "Unlabeled" objects in the CSV.',action='store_true')
    args = parser.parse_args()

    # Check if the input CSV file exists
    if not os.path.exists(args.input_csv):
        print(f"Error: The input CSV file '{args.input_csv}' does not exist.")
        exit(1)
    
    # Check if the output CSV file exists
    if os.path.exists(args.output_csv) and not args.overwrite:
        print(f"Error: The output CSV file '{args.output_csv}' already exists.")
        exit(1)

    convert_optitrack_to_mot(args.input_csv, args.output_csv, args.objects, args.unit_conversion, args.ignore_missing_data, args.out_frame_rate, args.ignore_unlabeled_objects)
