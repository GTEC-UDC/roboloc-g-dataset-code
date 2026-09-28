# Gantry-OptiTrack Alignment (Translation and Rotation Only)

This document describes the new `run_alignment.py` program, which performs only the basic alignment (translation and rotation) between gantry and OptiTrack coordinate systems, without the more complex calibration transformations.

## Overview

The original `run_calibration.py` program performs two main operations:
1. **Alignment**: Basic coordinate system alignment using translation, rotation, and time shift (7 parameters)
2. **Calibration**: Complex nonlinear corrections using first and second-order transformation matrices (18 parameters total)

The new `run_alignment.py` program performs **only the alignment step**, which is often sufficient for many applications and is much faster to compute.

## Alignment Parameters

The alignment uses up to 7 parameters to transform the OptiTrack coordinate system to match the gantry coordinate system:

1. **Translation (3 parameters)**:
   - `x_shift`: Translation along X-axis (mm)
   - `y_shift`: Translation along Y-axis (mm) 
   - `z_shift`: Translation along Z-axis (mm)

2. **Rotation (3 parameters)**:
   - `rot_x`: Rotation around X-axis (radians)
   - `rot_y`: Rotation around Y-axis (radians)
   - `rot_z`: Rotation around Z-axis (radians)

3. **Time shift (1 parameter)**:
   - `t_shift`: Time offset between systems (seconds)

## Usage

### Downloaded dataset

After extracting `GANTRY_MEASUREMENTS.zip` and `OPTITRACK_MEASUREMENTS_CSV.zip` with the downloader, run `bash align_captures.sh` from this directory to align the seven moving takes. It writes JSON files to `alignment_results/`, which are read by the relative-position and ground-truth scripts. Set `ROBOLOC_G_DATA_DIR` if the archives were downloaded elsewhere. Running it overwrites the JSON files already tracked in that directory.

### Basic Usage

```bash
python run_alignment.py --gantry take_gantry.csv --optitrack take_optitrack.csv --alignment alignment_params.npy
```

### With JSON Output (Full Precision)

```bash
python run_alignment.py --gantry take_gantry.csv --optitrack take_optitrack.csv --alignment alignment_params.npy --alignment-json alignment_params.json
```

### With Fixed Time Shift

```bash
python run_alignment.py --gantry take_gantry.csv --optitrack take_optitrack.csv --alignment alignment_params.npy --fix-time-shift -8.5
```

### With Maximum Rotation Constraint

```bash
python run_alignment.py --gantry take_gantry.csv --optitrack take_optitrack.csv --alignment alignment_params.npy --max-rotation 10.0
```

### Combined Constraints

```bash
python run_alignment.py --gantry take_gantry.csv --optitrack take_optitrack.csv --alignment alignment_params.npy --fix-time-shift -8.5 --max-rotation 5.0
```

### All Options

```bash
python run_alignment.py \
    --gantry take_gantry.csv \
    --optitrack take_optitrack.csv \
    --alignment alignment_params.npy \
    --alignment-json alignment_params.json \
    --fix-time-shift -8.5 \
    --max-rotation 10.0 \
    --remove-bad-frames \
    --bad-frames bad_frames.json \
    --alignment-init alignment_init.json
```

### Options

- `--gantry`: Path to CSV file with gantry movement data
- `--optitrack`: Path to CSV file with OptiTrack movement data  
- `--alignment`: Path to save/load alignment parameters file (.npy format)
- `--alignment-json`: Path to save alignment parameters in JSON format with full precision
- `--fix-time-shift`: Fix time shift to this value (seconds) instead of optimizing it
- `--max-rotation`: Maximum allowed rotation in degrees (applies to all three axes)
- `--remove-bad-frames`: Remove bad frames from data when a bad-frames file is supplied (default: False)
- `--bad-frames`: Path to bad frames data file (default: bad_frames.json)
- `--alignment-init`: Path to initial alignment parameters file (default: alignment_init.json)

## New Features

### Fixed Time Shift

When you know the approximate time offset between systems, you can fix the time shift parameter:

```bash
--fix-time-shift -8.5
```

**Benefits:**
- Reduces optimization to 6 parameters (faster computation)
- Prevents time shift from compensating for spatial misalignments
- Useful when time synchronization is known or measured independently
- More stable optimization when spatial alignment is the primary concern

**When to use:**
- Time offset is known from external synchronization
- Previous alignment runs suggest consistent time shift
- Want to isolate spatial alignment issues
- Optimization is unstable with full 7-parameter search

### Maximum Rotation Constraint

Limit the maximum allowed rotation angles during optimization:

```bash
--max-rotation 10.0  # Maximum ±10 degrees on all axes
```

**Benefits:**
- Prevents unrealistic rotation solutions
- Improves optimization stability
- Faster convergence when coordinate systems are nearly aligned
- Avoids local minima with large rotations

**When to use:**
- Coordinate systems are known to be roughly aligned
- Physical setup constrains possible rotations
- Previous alignments show small rotation requirements
- Want to prevent optimization from finding unrealistic solutions

## Optimization Modes

| Mode | Parameters Optimized | Use Case |
|------|---------------------|----------|
| **Standard** | 7 (translation + rotation + time) | Full automatic alignment |
| **Fixed Time** | 6 (translation + rotation) | Known time offset |
| **Constrained Rotation** | 7 (with rotation bounds) | Nearly aligned systems |
| **Combined** | 6 (with rotation bounds) | Known time + nearly aligned |

## Output Formats

The program can save alignment parameters in two formats:

### 1. NumPy Binary Format (.npy)
- Compact binary storage
- Fast loading in Python
- Used for computational processing

### 2. JSON Format (.json)
- Human-readable text format
- Full numeric precision preserved
- Includes metadata and structured organization
- Easy to parse in any programming language

## JSON Output Structure

The JSON output includes comprehensive metadata and structured parameter organization:

```json
{
  "metadata": {
    "timestamp": "2024-06-30T20:30:45.123456",
    "program": "run_alignment.py",
    "description": "Gantry-OptiTrack alignment parameters (translation and rotation only)",
    "input_files": {
      "gantry": "take_gantry.csv",
      "optitrack": "take_optitrack.csv"
    }
  },
  "alignment_parameters": {
    "translation": {
      "x_shift_mm": 2941.201289924567,
      "y_shift_mm": 2284.736949332145,
      "z_shift_mm": -2465.873819741234
    },
    "rotation": {
      "x_rotation_rad": 0.002016457502345,
      "y_rotation_rad": 0.001556375043278,
      "z_rotation_rad": -0.096578525511234,
      "x_rotation_deg": 0.115534500234567,
      "y_rotation_deg": 0.089173720987654,
      "z_rotation_deg": -5.533541901234567
    },
    "time_shift": {
      "t_shift_seconds": -8.708000000141173
    }
  },
  "results": {
    "final_mse_error": 517.371090216155,
    "parameter_count": 7,
    "raw_parameters_array": [2941.201289924567, 2284.736949332145, -2465.873819741234, 0.002016457502345, 0.001556375043278, -0.096578525511234, -8.708000000141173]
  }
}
```

## Testing

Use the provided test script to verify the alignment functionality:

```bash
# Test with circle dataset (default) - includes JSON output
python test_alignment.py

# Test all scenarios with specific dataset
python test_alignment.py random1

# Show help and available options
python test_alignment.py help
```

**Test scenarios include:**
1. **Standard alignment** - Optimize all 7 parameters
2. **Fixed time shift** - Optimize 6 parameters with fixed time
3. **Maximum rotation constraint** - Limit rotation angles
4. **Combined constraints** - Fixed time + constrained rotation

Available test datasets: `circle`, `random1`, `random2`, `zigzag1`, `zigzag2`, `zigzag3`, `zigzag4`

## Differences from Full Calibration

| Feature | `run_alignment.py` | `run_calibration.py` |
|---------|-------------------|----------------------|
| Parameters | 6-7 (translation, rotation, time) | 25 (7 alignment + 18 calibration) |
| Transformations | Linear (rigid body) | Nonlinear (quadratic corrections) |
| Computation Time | Fast | Slower |
| Accuracy | Good for basic alignment | Higher precision |
| Use Case | Initial alignment, quick setup | Final precision calibration |
| Output Formats | .npy + .json | .npy only |
| Constraints | Time shift, rotation bounds | None |

## Mathematical Model

### Alignment Transformations

The alignment applies the following transformations in order:

1. **Translation**: `pos' = pos + [x_shift, y_shift, z_shift]`
2. **Rotation around X**: `pos' = R_x(rot_x) * pos'`
3. **Rotation around Y**: `pos' = R_y(rot_y) * pos'`
4. **Rotation around Z**: `pos' = R_z(rot_z) * pos'`
5. **Time shift**: `time' = time + t_shift`

### Optimization Constraints

- **Translation bounds**: Unlimited (no constraints)
- **Rotation bounds**: 
  - Default: ±π/32 radians around initial guess
  - With `--max-rotation N`: ±N degrees from zero
- **Time shift**: 
  - Default: Optimized as free parameter
  - With `--fix-time-shift T`: Fixed to T seconds

### Full Calibration Model (for reference)

The full calibration uses: `pos_optitrack = pos_gantry * A + pos_gantry² * B + C`

Where:
- `A`: 3×3 first-order transformation matrix
- `B`: 3×3 second-order transformation matrix  
- `C`: 3×1 offset vector

## Output

The program outputs:
- Alignment parameters saved to `.npy` file (binary format)
- Alignment parameters saved to `.json` file (text format with metadata) - optional
- Summary of results including:
  - Translation values (x, y, z)
  - Rotation values in radians and degrees
  - Time shift in seconds
  - Final alignment error (MSE)
  - Optimization information (parameter count, constraints applied)

## Example Output

### Standard Alignment (7 parameters)
```
============================================================
ALIGNMENT RESULTS
============================================================
Translation (x, y, z): [2941.20, 2284.74, -2465.87]
Rotation (x, y, z) [rad]: [0.002, 0.002, -0.097]
Rotation (x, y, z) [deg]: [0.12, 0.09, -5.53]
Time shift [s]: -8.708
Final alignment error (MSE): 517.371090
============================================================
Optimizing 7 parameters: translation(3) + rotation(3) + time_shift(1)
Alignment parameters saved to: alignment_params.npy
Alignment parameters saved to JSON: alignment_params.json
```

### Fixed Time Shift (6 parameters)
```
============================================================
ALIGNMENT RESULTS
============================================================
Translation (x, y, z): [2938.45, 2281.12, -2467.23]
Rotation (x, y, z) [rad]: [0.003, 0.001, -0.095]
Rotation (x, y, z) [deg]: [0.17, 0.06, -5.44]
Time shift [s]: -8.500 (fixed)
Final alignment error (MSE): 518.123456
============================================================
Optimizing 6 parameters: translation(3) + rotation(3)
Time shift fixed to: -8.5 seconds
```

## When to Use Alignment vs. Full Calibration

### Use Alignment Only When:
- Quick setup and testing
- Basic coordinate system alignment is sufficient
- Fast computation is required
- Initial assessment of data quality
- Working with well-calibrated systems
- Need human-readable parameter files (JSON)
- Want to apply constraints (fixed time, rotation limits)

### Use Full Calibration When:
- Maximum precision is required
- System has nonlinear distortions
- Final production/research setup
- Detailed error analysis is needed
- Time is not a constraint

## Integration and Data Exchange

The JSON output format makes it easy to:
- Import parameters into other software/languages
- Store results in databases
- Generate reports and documentation
- Share results with collaborators
- Archive experimental configurations
- Debug and validate alignment processes

## Troubleshooting

### Optimization Not Converging
- Try `--max-rotation` with smaller values (e.g., 5-15 degrees)
- Use `--fix-time-shift` if time offset is approximately known
- Check initial parameters in `alignment_init.json`

### Unrealistic Rotation Values
- Use `--max-rotation` to constrain rotation angles
- Verify coordinate system conventions match expectations
- Check input data quality and synchronization

### Time Shift Issues
- Use `--fix-time-shift` with externally measured offset
- Verify timestamp formats and time base consistency
- Check for clock drift or synchronization problems
