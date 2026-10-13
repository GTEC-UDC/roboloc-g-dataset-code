# Gantry-OptiTrack Alignment

This document describes the `run_alignment.py` program, which aligns the OptiTrack positions of a take with the gantry positions.

## Overview

The `run_calibration.py` program of the [linuxcnc_gantry_robot](https://github.com/GTEC-UDC/linuxcnc_gantry_robot) repository (`calibration/src/`) performs two main operations:
1. **Alignment**: Coordinate system alignment with a time offset, a rotation and a translation
2. **Calibration**: Position-dependent correction of the gantry with a polynomial model

The `run_alignment.py` program performs **only the alignment step**, with the same code (`fit_alignment` of `data.py`).

## Alignment Model

The alignment transforms the OptiTrack positions to the gantry coordinate system. The aligned position at time `t` is

```
pos_aligned(t) = R @ pos(t - time_offset) + translation
```

with these parameters (class `AlignmentTransform` of `data.py`):

- `time_offset`: Time offset between the two systems (seconds)
- `rotation`: Rotation angles `(rx, ry, rz)` in radians about the fixed X, Y and Z axes, applied in that order (`R = Rz @ Ry @ Rx`)
- `translation`: Translation `(tx, ty, tz)` in mm

The gantry positions are interpolated at the times of the OptiTrack samples. For a given time offset, the rotation and the translation that minimize the mean squared distance between the gantry and the aligned OptiTrack positions are computed with the Kabsch algorithm. The time offset is found with a numerical minimization of that error (Brent's method of `scipy.optimize.minimize_scalar`). This minimization is local, so it must start close to the real offset (see `init_time_offset` in the configuration).

## Usage

### Downloaded dataset

After extracting `GANTRY_MEASUREMENTS.zip` and `OPTITRACK_MEASUREMENTS_CSV.zip` with the downloader, run `bash align_captures.sh` from this directory to align the seven moving takes. It writes JSON files to `alignment_results/`, which are read by the relative-position and ground-truth scripts. Set `ROBOLOC_G_DATA_DIR` if the archives were downloaded elsewhere. Running it overwrites the JSON files already tracked in that directory.

### Single take

```bash
python run_alignment.py --gantry take_gantry.csv --optitrack take_optitrack.csv --alignment-json alignment_params.json
```

### Options

- `--gantry`: Path to CSV file with gantry movement data
- `--optitrack`: Path to CSV file with OptiTrack movement data
- `--alignment-json`: Path to save the alignment in JSON format. If not given, the results are only printed
- `--config`: Path to the alignment configuration file (default: `config.json` in this directory)

### Configuration

```json
{
  "alignment": {
    "init_time_offset": 0,
    "minimize_options": {
      "method": "brent",
      "tolerance": 1e-9,
      "display": true
    }
  }
}
```

- `alignment`: Settings of the fit, as in the configuration of `run_calibration.py`. `init_time_offset` is the time offset in seconds where the search starts

The alignment is fitted with all the OptiTrack samples inside the gantry log, which starts about 1 s after the platform starts to move.

## JSON Output Structure

```json
{
  "metadata": {
    "timestamp": "2026-10-13T11:26:50.854645",
    "program": "run_alignment.py",
    "description": "Gantry-OptiTrack alignment parameters",
    "input_files": {
      "gantry": "random2_gantry.csv",
      "optitrack": "random2_optitrack.csv"
    }
  },
  "alignment_parameters": {
    "time_offset": 0.01624807287138978,
    "rotation": [
      0.011734656703600077,
      -0.003612942436676869,
      -1.6512956171140143
    ],
    "translation": [
      2459.9736634675146,
      2448.8967136687297,
      -2445.4867109325046
    ]
  },
  "results": {
    "mean_distance_error": 3.150486874681789,
    "mean_square_error": 11.59100740280555,
    "input_samples_used": 18873
  }
}
```

- `alignment_parameters`: The alignment, with the fields of `AlignmentTransform`
- `mean_distance_error`: Mean distance between the gantry and the aligned OptiTrack positions, in mm
- `mean_square_error`: Mean squared distance between the same positions, in mm^2
- `input_samples_used`: Number of samples used to fit the alignment

## Testing

`test_alignment.py` runs the alignment on a take of the dataset and shows the contents of the JSON file that it writes:

```bash
# Test with circle dataset (default)
python test_alignment.py

# Test with specific dataset
python test_alignment.py random1
```

Available test datasets: `circle`, `random1`, `random2`, `zigzag1`, `zigzag2`, `zigzag3`, `zigzag4`

## Output

The program prints the time offset, the rotation, the translation, the two errors and the number of samples, and saves them to the JSON file if requested.

```
============================================================
ALIGNMENT RESULTS
============================================================
Time offset [s]: 0.01624807287138978
Rotation (x, y, z) [rad]: (0.011734656703600077, -0.003612942436676869, -1.6512956171140143)
Translation (x, y, z) [mm]: (2459.9736634675146, 2448.8967136687297, -2445.4867109325046)
Mean distance error [mm]: 3.150487
Mean square error [mm^2]: 11.591007
Input samples used: 18873
============================================================
```

## Troubleshooting

### Time offset far from the expected value
- The search of the time offset is local. Set `init_time_offset` in the configuration to an approximate value of the offset
- Verify timestamp formats and time base consistency

### Insufficient data overlap
- The gantry and OptiTrack records must overlap in time. Check the capture start time of the OptiTrack file and the timestamps of the gantry file
