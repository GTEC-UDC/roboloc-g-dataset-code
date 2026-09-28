# Ground Truth Generation

This system generates ground truth CSV files containing precise positions of all tracked objects (Grua, UWB_tag, FTM_tag, Feet) for each take. The ground truth combines:

1. **Gantry trajectory data** (precise machine coordinates)
2. **Relative positions from still take** (highest quality measurements) 
3. **Alignment transformation parameters** (OptiTrack ↔ Gantry coordinate transformation)
4. **Optional time synchronization** (align with OptiTrack timing)

## Key Features

- **Dual coordinate systems**: Generates both gantry and OptiTrack coordinate files
- **Consistent time indexing**: Both output CSV files have the same time values
- **Optional time synchronization**: Can apply alignment time shift to both files
- **High precision**: 0.01 mm coordinate precision
- **Quality-based approach**: Uses best available data sources for each component

## Time Synchronization Options

### Default Mode (No Time Shift)
```bash
python3 generate_ground_truth.py random2
```
- **Gantry CSV**: Original gantry timestamps
- **OptiTrack CSV**: Original gantry timestamps (no time shift)
- **Use case**: When you want consistent timing across both coordinate systems using gantry timing as reference

### Synchronized Mode (With Time Shift)
```bash
python3 generate_ground_truth.py random2 --apply-time-shift
```
- **Gantry CSV**: Gantry timestamps - alignment time shift (converted to OptiTrack timing)
- **OptiTrack CSV**: Gantry timestamps - alignment time shift (converted to OptiTrack timing)  
- **Use case**: When you want to synchronize with OptiTrack timing for comparison with actual OptiTrack measurements

## Scripts

### generate_ground_truth.py

Main script for generating ground truth data for a single take.

**Usage:**
```bash
python3 generate_ground_truth.py <take_name> [options]
```

**Arguments:**
- `take_name`: Name of the take (e.g., 'random2', 'circle')

**Options:**
- `--gantry-csv`: Path to gantry CSV file (default: auto-detect)
- `--relative-positions`: Relative positions JSON file (default: still_relative_positions.json)
- `--alignment-json`: Alignment parameters JSON file (default: random2_alignment.json)
- `--output-dir`: Output directory (default: `../data/roboloc-g/generated/ground_truth_results/`)
- `--apply-time-shift`: Convert to OptiTrack timing (subtracts alignment time shift)
- `--verbose`, `-v`: Enable verbose logging

**Examples:**
```bash
# Generate with original gantry timing
python3 generate_ground_truth.py random2 --verbose

# Generate with OptiTrack timing (subtracts time shift)
python3 generate_ground_truth.py random2 --apply-time-shift --verbose

# Use custom files
python3 generate_ground_truth.py circle \
    --gantry-csv ../data/roboloc-g/GANTRY_MEASUREMENTS/circle_gantry.csv \
    --relative-positions relative_position_results/still_relative_positions.json \
    --alignment-json alignment_results/random2_alignment.json \
    --apply-time-shift
```

### generate_all_ground_truth.sh

Batch script for generating ground truth data for all available takes.

**Configuration:**
Edit the script to set time synchronization mode:
```bash
# Set to "true" to convert both CSV files to OptiTrack timing (subtracts alignment time shift)
# Set to "false" to keep original gantry timestamps in both CSV files
APPLY_TIME_SHIFT="false"
```

**Usage:**
```bash
./generate_all_ground_truth.sh
```

**Features:**
- Processes all takes with gantry data: circle, random1, random2, still, zigzag1-4
- Uniform processing for all takes using the Python script
- Shows progress and file sizes
- Reports success/failure summary
- Configurable time synchronization mode

## Output Format

### CSV Structure
Both gantry and OptiTrack CSV files have identical structure:

```csv
time,Grua.X,Grua.Y,Grua.Z,UWB_tag.X,UWB_tag.Y,UWB_tag.Z,FTM_tag.X,FTM_tag.Y,FTM_tag.Z,Feet.X,Feet.Y,Feet.Z
0.0,2500.0,2500.0,-800.0,2401.75,2250.35,-864.83,2623.63,2260.29,-872.75,2501.72,2231.07,-2372.33
...
```

### File Naming Convention
- **Gantry coordinates**: `{take_name}_ground_truth_gantry.csv`
- **OptiTrack coordinates**: `{take_name}_ground_truth_optitrack.csv`

### Coordinate Systems
- **Gantry coordinates**: Machine coordinate system (mm)
- **OptiTrack coordinates**: OptiTrack coordinate system (mm)
- **Time**: Seconds (original gantry timing or synchronized timing)

## Methodology

### 1. Data Sources
- **Gantry trajectory**: `../data/roboloc-g/GANTRY_MEASUREMENTS/{take}_gantry.csv`
- **Relative positions**: `relative_position_results/still_relative_positions.json`
- **Alignment parameters**: `alignment_results/random2_alignment.json`

### 2. Ground Truth Generation Process

1. **Load gantry trajectory** with precise machine positions
2. **Calculate absolute positions** by adding relative offsets to gantry position:
   ```
   UWB_tag_position = Grua_position + UWB_relative_offset
   FTM_tag_position = Grua_position + FTM_relative_offset  
   Feet_position = Grua_position + Feet_relative_offset
   ```
3. **Transform to OptiTrack coordinates** using inverse alignment transformation
4. **Apply time synchronization** (optional) using alignment time shift

### 3. Coordinate Transformation

The alignment parameters transform OptiTrack → Gantry coordinates. For ground truth generation, we apply the **inverse transformation** (Gantry → OptiTrack):

**Original transformation order:**
1. Translate by (x_shift, y_shift, z_shift)
2. Rotate around X-axis by x_rotation_rad
3. Rotate around Y-axis by y_rotation_rad  
4. Rotate around Z-axis by z_rotation_rad
5. Apply time shift

**Inverse transformation order:**
1. Reverse Z rotation: -z_rotation_rad
2. Reverse Y rotation: -y_rotation_rad
3. Reverse X rotation: -x_rotation_rad
4. Reverse translation: (-x_shift, -y_shift, -z_shift)
5. Apply time shift (optional)

### 4. Time Synchronization

**Without --apply-time-shift flag:**
- Both CSV files use original gantry timestamps
- Ensures consistent timing across coordinate systems
- Suitable for analysis using gantry timing as reference

**With --apply-time-shift flag:**
- Both CSV files have timestamps converted to OptiTrack timing (subtracts alignment time offset)
- Synchronizes with OptiTrack measurement timing
- Suitable for comparison with actual OptiTrack data

## Quality Metrics

### Data Sources Used
- **Gantry trajectory**: Machine precision (±0.01 mm typical)
- **Relative positions**: Still take measurements (excellent quality, <1 mm std dev)
- **Alignment transformation**: random2 alignment (3.14 mm MSE error)

### Expected Precision
- **Spatial coordinates**: 0.01 mm resolution
- **Time synchronization**: Microsecond precision
- **Overall accuracy**: Limited by alignment transformation (~3 mm typical error)

## Generated Dataset

### File Statistics
```
circle: 433 data points (~47K-49K file size)
random1: 910 data points (~103K-108K file size)  
random2: 1572 data points (~175K-185K file size)
still: 2 data points (~400B file size) - start and end of recording
zigzag1-4: 984-1196 data points (~110K-135K file size each)
```

### Quality Assessment
- **Best take for analysis**: random2 (most data points, good trajectory coverage)
- **Reference alignment**: random2_alignment.json (lowest error at 3.14 mm MSE)
- **Reference relative positions**: still_relative_positions.json (all objects rated "excellent")

## Usage Examples

### Basic Ground Truth Generation
```bash
# Generate for single take (gantry timing)
python3 generate_ground_truth.py random2 --verbose

# Generate for single take (OptiTrack timing)  
python3 generate_ground_truth.py random2 --apply-time-shift --verbose

# Generate for all takes
./generate_all_ground_truth.sh
```

### Analysis Examples
```bash
# Compare ground truth with actual OptiTrack measurements (OptiTrack timing)
python3 generate_ground_truth.py random2 --apply-time-shift
# Then compare random2_ground_truth_optitrack.csv with ../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/random2_optitrack.csv

# Use ground truth for algorithm validation (gantry timing)
python3 generate_ground_truth.py random2
# Use both random2_ground_truth_gantry.csv and random2_ground_truth_optitrack.csv
```

## Files Generated

After running the batch script:

```
../data/roboloc-g/generated/ground_truth_results/
├── circle_ground_truth_gantry.csv     (433 points, 47K)
├── circle_ground_truth_optitrack.csv  (433 points, 49K)
├── random1_ground_truth_gantry.csv    (910 points, 103K)
├── random1_ground_truth_optitrack.csv (910 points, 108K)
├── random2_ground_truth_gantry.csv    (1572 points, 175K)
├── random2_ground_truth_optitrack.csv (1572 points, 185K)
├── still_ground_truth_gantry.csv      (2 points, 400B)
├── still_ground_truth_optitrack.csv   (2 points, 400B)
├── zigzag1_ground_truth_gantry.csv    (984 points, 110K)
├── zigzag1_ground_truth_optitrack.csv (984 points, 119K)
├── zigzag2_ground_truth_gantry.csv    (984 points, 110K)
├── zigzag2_ground_truth_optitrack.csv (984 points, 119K)
├── zigzag3_ground_truth_gantry.csv    (1196 points, 134K)
├── zigzag3_ground_truth_optitrack.csv (1196 points, 144K)
├── zigzag4_ground_truth_gantry.csv    (1196 points, 134K)
└── zigzag4_ground_truth_optitrack.csv (1196 points, 144K)
```

## Dependencies

### Required Python Packages
```
pandas>=1.3.0
numpy>=1.20.0
```

### Required Files
- Gantry measurement CSV files
- Still take relative position analysis results
- Random2 alignment parameters
- Coordinate transformation utilities

## Limitations

### Assumptions
- **Rigid body assumption**: Objects maintain fixed relative positions
- **Linear alignment**: Uses only translation, rotation, and time shift (no nonlinear corrections)
- **Measurement quality**: Assumes still take provides the most accurate relative positions

### Known Issues
- **Coordinate precision**: Limited by original gantry and OptiTrack measurement precision
- **Time synchronization**: Accuracy depends on alignment quality
- **Motion artifacts**: Does not account for dynamic effects during motion

## Future Improvements

### Potential Enhancements
- **Dynamic relative positions**: Account for object movement relative to gantry
- **Nonlinear corrections**: Include calibration parameters for higher accuracy
- **Multi-take fusion**: Combine multiple takes for improved relative position estimates
- **Uncertainty quantification**: Add confidence intervals to ground truth positions
