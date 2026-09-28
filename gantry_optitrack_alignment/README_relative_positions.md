# OptiTrack Relative Position Analysis Tool

This script analyzes the relative positions of objects tracked by OptiTrack to a reference object (typically "Grua"). Since all objects are fixed to the same structure, their relative positions should remain constant throughout the capture.

**Location**: This script is located in the `gantry_optitrack_alignment` directory alongside the alignment utilities.

**Units**: All calculations are performed in millimeters to be consistent with the alignment parameters. The script automatically reads the OptiTrack "Length Units" metadata and converts the data accordingly.

## Features

- Automatically detects rigid body objects in OptiTrack CSV files
- Reads OptiTrack metadata to handle different length units correctly
- Calculates relative positions of all objects to a reference object (in millimeters)
- Provides statistical analysis of position consistency
- Optionally transforms coordinates to gantry system using alignment JSON files
- Exports results in CSV and JSON formats

## Usage

### Basic Analysis (OptiTrack coordinates only)
```bash
cd gantry_optitrack_alignment
python3 analyze_relative_positions.py ../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/still_optitrack.csv
```

### Analysis with Gantry Coordinate Transformation
```bash
cd gantry_optitrack_alignment
python3 analyze_relative_positions.py ../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/random2_optitrack.csv \
  --alignment-json alignment_results/random2_alignment.json
```

### Save Results to Files
```bash
cd gantry_optitrack_alignment
python3 analyze_relative_positions.py ../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/still_optitrack.csv \
  --output-csv relative_positions.csv \
  --output-json position_statistics.json
```

### Change Reference Object
```bash
cd gantry_optitrack_alignment
python3 analyze_relative_positions.py ../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/still_optitrack.csv \
  --reference-object UWB_tag
```

## Command Line Options

- `optitrack_csv`: Path to the OptiTrack CSV file (required)
- `--alignment-json`: Path to alignment JSON file for gantry coordinate transformation
- `--reference-object`: Name of reference object (default: "Grua")
- `--output-csv`: Save detailed results to CSV file
- `--output-json`: Save statistics to JSON file
- `--verbose, -v`: Enable verbose logging

## Output

### Console Output
The script displays a summary showing:
- Original OptiTrack units and conversion information
- Mean relative positions for each object (in mm)
- Standard deviations (measure of consistency, in mm)
- Distance statistics from reference object (in mm)
- Quality assessment (excellent/good/fair/poor)
- Position consistency metrics

### CSV Output (--output-csv)
Contains frame-by-frame data with columns (all positions in mm):
- `frame`, `time`: Frame number and timestamp
- `{object}_rel_X/Y/Z`: Relative positions to reference object
- `{object}_distance`: Distance from reference object
- `{object}_abs_X/Y/Z`: Absolute positions
- `{object}_gantry_X/Y/Z`: Gantry coordinates (if alignment provided)
- `{object}_gantry_rel_X/Y/Z`: Relative positions in gantry coordinates

### JSON Output (--output-json)
Contains statistical analysis for each object (all values in mm):
- Mean and standard deviation of relative positions
- Distance statistics (mean, std, min, max)
- Position consistency metrics (coefficient of variation)
- Quality assessment
- Sample count

## Quality Assessment

The script evaluates the consistency of relative positions using millimeter thresholds:

- **Excellent**: Position variation < 1mm, distance variation < 1%
- **Good**: Position variation < 5mm, distance variation < 5%
- **Fair**: Position variation < 10mm, distance variation < 10%
- **Poor**: Position variation ≥ 10mm or distance variation ≥ 10%

For fixed objects, you should expect "Excellent" consistency in distance measurements.

## Example Output

```
================================================================================
RELATIVE POSITION ANALYSIS SUMMARY
================================================================================
Reference object: Grua
Original OptiTrack units: Millimeters
Analysis units: millimeters
Coordinate systems: OptiTrack + Gantry

UWB_tag:
  Quality: EXCELLENT
  Valid samples: 1349
  OptiTrack relative position (mm):
    Mean: X=-98.25, Y=-249.65, Z=-64.83
    Std:  X=15.80, Y=24.70, Z=17.70
  Distance from Grua: 276012.40 ± 26.70 mm
  Gantry relative position (mm):
    Mean: X=-238.66, Y=117.87, Z=-67.99
    Std:  X=16.30, Y=24.70, Z=17.70
  Position consistency (coefficient of variation):
    Distance CV: 0.000
    Assessment: Excellent (<1%)
```

## Unit Handling

The script automatically handles different OptiTrack unit systems:
- **Millimeters**: Used directly (conversion factor: 1.0)
- **Centimeters**: Converted to mm (conversion factor: 10.0)
- **Meters**: Converted to mm (conversion factor: 1000.0)
- **Inches**: Converted to mm (conversion factor: 25.4)
- **Feet**: Converted to mm (conversion factor: 304.8)

This ensures consistency with the alignment parameters, which are stored in millimeters.

## Dependencies

- Python 3.x
- pandas
- numpy
- Access to local `data` and `coordinates_utils` modules

## Notes

- The script automatically detects all rigid body objects in the OptiTrack CSV
- Objects with ":Marker" in their names (individual markers) are excluded
- All coordinate calculations are performed in millimeters for consistency with alignment
- Distance consistency is typically the most reliable metric for assessing relative position quality 
- The script must be run from within the `gantry_optitrack_alignment` directory
