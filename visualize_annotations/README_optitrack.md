# OptiTrack CSV Support in Video Annotation Visualizer

The `visualize_annotations.py` script now supports direct OptiTrack CSV files for 3D position visualization.

## Usage

### Basic OptiTrack Visualization
```bash
python visualize_annotations.py --optitrack_file path/to/optitrack.csv --video_file path/to/video.mp4
```

### With Specific Objects
```bash
python visualize_annotations.py --optitrack_file path/to/optitrack.csv --video_file path/to/video.mp4 --optitrack_objects Grua UWB_tag FTM_tag
```

### With Camera Configuration
```bash
python visualize_annotations.py --optitrack_file path/to/optitrack.csv --video_file path/to/video.mp4 --config_dir path/to/camera_configs
```

### With Marker Visualization
```bash
# Show object markers as circles and unlabeled markers as crosses
python visualize_annotations.py --optitrack_file path/to/optitrack.csv --video_file path/to/video.mp4 --config_dir path/to/camera_configs --show_object_markers --show_unlabeled_markers

# Show only object markers
python visualize_annotations.py --optitrack_file path/to/optitrack.csv --video_file path/to/video.mp4 --config_dir path/to/camera_configs --show_object_markers
```

### Example Output with Frame Rate Detection
```
Detected 30.0 FPS in the input video.
Total 900 frames in the input video.

Loading OptiTrack annotations from: ../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/circle_optitrack.csv
Detected length units: Millimeters
Using conversion factor: 0.001 (to convert to meters)
OptiTrack frame rate: 120.0 Hz
Video frame rate: 30.0 fps
Frame rate mismatch detected:
  OptiTrack: 120.0 Hz
  Video: 30.0 fps
  Ratio: 4.00
  Strategy: Downsampling OptiTrack (keeping every 4 frames)

Selected objects and assigned IDs:
  Grua (Type: Rigid Body): ID Grua
  UWB_tag (Type: Rigid Body): ID UWB_tag
  FTM_tag (Type: Rigid Body): ID FTM_tag
  Feet (Type: Rigid Body): ID Feet
```

### Example Output with Markers
```
# With --show_object_markers --show_unlabeled_markers

Selected objects and assigned IDs:
  Grua (Type: Rigid Body): ID Grua
  Grua:Marker1 (Type: Rigid Body Marker): ID Grua:Marker1
  Grua:Marker2 (Type: Rigid Body Marker): ID Grua:Marker2
  Grua:Marker3 (Type: Rigid Body Marker): ID Grua:Marker3
  UWB_tag (Type: Rigid Body): ID UWB_tag
  UWB_tag:Marker1 (Type: Rigid Body Marker): ID UWB_tag:Marker1
  ... [more object markers] ...
  Unlabeled 1424 (Type: Marker): ID Unlabeled 1424
  Unlabeled 1425 (Type: Marker): ID Unlabeled 1425
  ... [more unlabeled markers] ...

OptiTrack annotations loaded: 224 synchronized frames with 124 objects
```

## New Command Line Arguments

- `--optitrack_file`: Path to OptiTrack CSV file with 3D position data
- `--optitrack_objects`: Specific OptiTrack objects to visualize (omit to include all)
- `--optitrack_unit_conversion`: Override OptiTrack unit conversion factor to meters
- `--show_object_markers`: Show object markers as small circles (markers with ":Marker" in name)
- `--show_unlabeled_markers`: Show unlabeled markers as small crosses (markers named "Unlabeled {number}")

## Features

### Frame Rate Synchronization
The visualizer automatically detects and handles frame rate differences between OptiTrack CSV files and video files:

- **120 Hz OptiTrack → 30 fps Video**: Downsampling (keeps every 4th frame)
- **120 Hz OptiTrack → 60 fps Video**: Downsampling (keeps every 2nd frame)  
- **120 Hz OptiTrack → 24 fps Video**: Downsampling (keeps every 5th frame)
- **120 Hz OptiTrack → 25 fps Video**: Time-based interpolation
- **120 Hz OptiTrack → 120 fps Video**: Direct frame mapping

The synchronization strategy is automatically chosen based on the frame rate ratio:
- **Perfect integer ratios**: Use downsampling for efficiency
- **Non-integer ratios**: Use time-based interpolation for accuracy

### Other Features
1. **Automatic Unit Conversion**: Automatically detects and converts OptiTrack units (millimeters, centimeters, etc.) to meters
2. **Object Selection**: Choose specific rigid bodies or markers to visualize
3. **Marker Visualization**: 
   - **Object markers**: Show individual markers belonging to rigid bodies as small circles
   - **Unlabeled markers**: Show untracked markers as small crosses
4. **3D Position Mapping**: Automatically uses `--infer_bbox` mode for 3D position data
5. **Camera Calibration**: Works with existing camera configuration and calibration files

## OptiTrack CSV Format

The script expects standard OptiTrack CSV export format with:
- 7 header lines containing metadata, object types, names, IDs, components, and coordinate labels
- Position data for rigid bodies and/or individual markers
- Frame numbers and timestamps

## Example Dataset Files

From the `visualize_annotations/` directory, use the extracted OptiTrack measurements:
- `../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/circle_optitrack.csv`
- `../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/random1_optitrack.csv`
- `../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/zigzag1_optitrack.csv`
- etc.

## Video Recording

When using `--write_video`, the output filename will include the OptiTrack CSV filename for easy identification.

## Known Limitations

- Requires proper camera calibration files for accurate 3D-to-2D projection
- Large OptiTrack files may take longer to load initially
- Time-based interpolation is basic (no advanced smoothing or prediction)
