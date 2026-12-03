# RoboLoc-G Dataset Code

Code used to run the gantry trajectories of the [RoboLoc-G v3 dataset](https://doi.org/10.5281/zenodo.24752871) and to process its measurements.

The measurements and videos are distributed on Zenodo. This repository contains the associated code and some processing results.

The robot control and calibration software is maintained separately in [LinuxCNC Gantry Robot System](https://github.com/GTEC-UDC/linuxcnc_gantry_robot).

## Contents

- `gantry_optitrack_alignment/`: spatial and temporal alignment of gantry and OptiTrack measurements, relative-position analysis, ground-truth generation, and diagnostic plots. The small `alignment_results/` and `relative_position_results/` directories contain results used for the released dataset.
- `linuxcnc_measurement_runner/`: trajectory generation and measurement logging on the LinuxCNC machine.
- `visualize_annotations/`: shared projection code, video annotation viewer, and reproducible original/corrected external-camera poses. See the [calibration and visualization instructions](visualize_annotations/README.md).
- `tools/`: loaders for every modality, time alignment with the ground truth, and the baseline benchmark (see [Tools](#tools) below).
- `fixed_sensor_positions/`: measurements and code reproducing the original sensor positions (uncorrected references, analytical trilateration) and the corrected positions (cubic model, nonlinear least squares). See the [measurement procedure and reproduction commands](fixed_sensor_positions/README.md).

Each directory has more detailed documentation.

## Data

The measurements and videos are available from the RoboLoc-G dataset on Zenodo. They are not included here. They can be downloaded and extracted with the `scripts/download_dataset.py` script.

If no filenames are specified, the script downloads by default these archives:

- `GANTRY_LINUX_CNC.zip`
- `GANTRY_MEASUREMENTS.zip`
- `GROUND_TRUTH.zip`
- `GROUND_TRUTH_CORRECTED.zip`
- `OPTITRACK_CALIBRATION.zip`
- `OPTITRACK_MEASUREMENTS_CSV.zip`
- `SENSORS_MEASUREMENTS_CSV.zip`

To download and extract them run

```sh
python3 scripts/download_dataset.py --extract
```

The script saves archives, extracted files, and the dataset description in `data/roboloc-g/`, which is ignored by Git. Use `--list` to see all available files, specify Zenodo filenames to download a subset, or use `--all` for the full dataset. The `--dest` option changes the download directory.

The alignment, relative-position and ground-truth scripts use the extracted `GANTRY_MEASUREMENTS/` and `OPTITRACK_MEASUREMENTS_CSV/` directories in that location. If you download to another directory, set `ROBOLOC_G_DATA_DIR` to the directory passed to `--dest`.

Alignment, relative-position and ground-truth results are written under `gantry_optitrack_alignment/alignment_results/`, `gantry_optitrack_alignment/relative_position_results/` and `gantry_optitrack_alignment/ground_truth_results/`, respectively. The repository includes the alignment and relative-position JSON files used for the published ground truth; recalculating them overwrites these Git-tracked files. The generated ground-truth CSVs are ignored by Git.

## Tools

The `tools/` directory contains scripts to load and process the measurements:

- `roboloc_io.py`: functions to load the ground truth, UWB, FTM, IMU, and radar measurements into pandas DataFrames with a `time` column in Unix seconds.
- `align_to_ground_truth.py`: obtain the ground-truth position at the time of each sample of a stream (see [Time alignment with the ground truth](#time-alignment-with-the-ground-truth)).
- `baseline_localization.py` and `baseline_rme.py`: run a baseline benchmark of localization and radio map estimation with UWB and Wi-Fi FTM (see [Baseline benchmark](#baseline-benchmark)).

### Time alignment with the ground truth

The PCs and sensors of the dataset were synchronized by a local NTP server. However, the ground truth and the sensor streams do not have the same sampling times for their samples. Thus, to compare a measurement with the ground truth, the ground-truth position is interpolated at the time of the measurement.

The times and units in the files are:

- Ground truth (`GROUND_TRUTH/`, `GROUND_TRUTH_CORRECTED/`): Unix time in seconds, sampled at 10 Hz. Positions in millimetres.
- Sensor CSVs (`SENSORS_MEASUREMENTS_CSV/`): Unix time (`timestamp`) in nanoseconds. The UWB ranges (`range`) are in millimetres and the FTM ranges (`dist_est`) in metres.
- OptiTrack CSVs (`OPTITRACK_MEASUREMENTS_CSV/`): The file header gives the time of the start of the capture in the local time of the OptiTrack PC (Europe/Madrid). Positions in millimetres, in the OptiTrack coordinate system.

The repository provides the script `tools/align_to_ground_truth.py` to obtain the ground-truth position of a rigid body at the time of each sample of a stream. It is called as follows:

```sh
python3 tools/align_to_ground_truth.py MODALITY TAKE [--body BODY] [--gt {released,corrected}] [--per-take-alignment] [-o OUTPUT]
```

- `MODALITY`: The measurement stream, can be one of: `uwb`, `ftm`, `imu`, `radar_aop_scan`, `radar_isk0_scan`, `radar_isk1_scan`, `radar_isk0_cloud`, `radar_isk1_cloud` or `optitrack`.
- `TAKE`: The measurement take, can be one of: `circle`, `random1`, `random2`, `zigzag1` to `zigzag4`, or `still`.
- `--body`: The rigid body element whose ground-truth position is obtained. Can be one of the following: `Grua` (the z-axis platform), `UWB_tag`, `FTM_tag` or `Feet` (the mannequin feet). This parameter should be usually left empty so it is selected automatically depending on the `MODALITY`. By default, `UWB_tag` for `uwb` and `imu`, `FTM_tag` for `ftm`, `Feet` for the radars and `Grua` for `optitrack`.
- `--gt`: The ground-truth version, `released` (default) or `corrected`.
- `--per-take-alignment`: only for the `optitrack` modality. Use the alignment parameters fitted on the take instead of the default of `random2`. Note that the `still` take always uses those of `random2`.
- `-o`: The output CSV file (default: `{take}_{modality}_gt.csv`).

The script does the following:

1. Load the samples of the stream into a pandas DataFrame, with the time in Unix seconds (`time`):
   - For `uwb`, `ftm`, `imu` and `radar_*` modalities, load the data from the CSV of the selected take in `SENSORS_MEASUREMENTS_CSV/`.
   - For the `optitrack` modality, load the data of the selected rigid body (`--body`) from the CSV of the selected take in `OPTITRACK_MEASUREMENTS_CSV/`.
2. For the `optitrack` modality, align the samples in time and space with the gantry measurements:
    - Shift the trajectory by a linear interpolation given the estimated time offset.
    - Transform the positions to gantry coordinates, and add their `X`, `Y`, and `Z` coordinates as new columns to the DataFrame.

   Also, since OptiTrack stores the time as the elapsed seconds since the start of the capture, transform it to absolute time and update the `time` column of the DataFrame.

   The alignment parameters (time offset, rotation, and translation) are stored in `gantry_optitrack_alignment/alignment_results/`. The specific parameters used depend on the options specified in `--gt` and `--per-take-alignment`.
3. Load the ground truth of the take, in gantry coordinates, from `GROUND_TRUTH/` (the default) or `GROUND_TRUTH_CORRECTED/` (if `--gt corrected` is specified).
4. Linearly interpolate the ground-truth positions of the selected rigid body at each sample’s timestamp and add their `X`, `Y`, and `Z` coordinates as new columns to the DataFrame. Samples outside the time span of the ground truth get no position (NaN).
5. For the `uwb` and `ftm` modalities, calculate the distances from the ground-truth positions to the positions of the anchors and the ranging error, both in metres, and add them as new columns to the DataFrame.
6. For the `optitrack` modality, calculate the 3D distances between the OptiTrack positions and the ground truth of the same body, and add them as a new column to the DataFrame.
7. Write the DataFrame to the output CSV, with one row per sample.

Usage Examples:

```sh
# UWB ranges of the take circle, with the position of the UWB tag of the
# ground truth, the reference range to the anchor and the ranging error
python3 tools/align_to_ground_truth.py uwb circle -o circle_uwb_gt.csv

# FTM ranges of the take random2, with the position of the FTM tag of the
# corrected ground truth, the reference range to the anchor and the ranging error
python3 tools/align_to_ground_truth.py ftm random2 --gt corrected

# OptiTrack position of the UWB tag in the take zigzag1, aligned with the parameters
# fitted on zigzag1, with its ground-truth position and the 3D error between them
python3 tools/align_to_ground_truth.py optitrack zigzag1 --body UWB_tag --per-take-alignment
```

### Ground-truth versions

- `GROUND_TRUTH/`: the logged gantry positions plus the fixed offsets of the mobile elements, without correction. Accuracy against OptiTrack, over the dynamic takes: 4.52 mm RMSE for the platform, 4.41 to 4.78 mm for the tags, 7.01 mm for the mannequin feet.
- `GROUND_TRUTH_CORRECTED/`: the same, with the platform position mapped through the position-dependent correction of the gantry (`gantry_optitrack_alignment/correction_params/2025-04-09_correction.json`), fitted on a calibration capture of 2025-04-09. It is an offline estimate of the position reached; the campaign was not acquired with the correction active. Accuracy: 2.70 mm RMSE for the platform, 3.24 to 3.79 mm for the tags, 5.22 mm for the feet. Valid only inside the calibrated region (X 300-5000 mm, Y 300-4800 mm, Z -1050 to -650 mm), which contains all the takes.

The two versions differ by 3.7 to 4.4 mm on average in the platform position and at most by 7.5 mm.

To regenerate the corrected version:

```sh
python3 gantry_optitrack_alignment/generate_corrected_ground_truth.py
```

It writes `GROUND_TRUTH_CORRECTED/{take}_ground_truth_corrected_{gantry,optitrack}.csv` in the data directory and the alignment used for the OptiTrack-coordinate files in `gantry_optitrack_alignment/alignment_results/random2_alignment_corrected.json`.

### Baseline benchmark

`baseline_localization.py` estimates the horizontal position of each tag from UWB or Wi-Fi FTM ranges. It evaluates five methods: UWB least-squares multilateration, UWB EKF with raw ranges, UWB EKF with per-anchor offsets, FTM EKF with raw ranges and FTM EKF with per-anchor offsets. It reports the horizontal error as MAE, RMSE, median and 95th percentile, both for each test take and pooled across the test takes.

`baseline_rme.py` predicts the power received from each anchor at the test positions. It compares the training mean, a fitted log-distance model and k-nearest-neighbor interpolation. It reports RMSE and MAE in dB for UWB received signal strength and Wi-Fi FTM RSSI.

Both scripts use `random2` for training and the remaining takes for testing. The radio-map script excludes the static take. Ground-truth positions are interpolated at each measurement time, and measurements outside the ground-truth time span are excluded. Test takes may revisit training locations.

Run the scripts from the repository root:

```sh
python3 tools/baseline_localization.py --json localization.json
python3 tools/baseline_rme.py --json radio_map.json
```

Both commands use the corrected tag ground truth and corrected fixed-sensor coordinates by default. Add `--gt released` to use the uncorrected tag reference. Add `--anchors original` to load the original fixed-sensor survey from `fixed_sensor_positions/results/original/positions.csv` at full precision. These options are independent, so changing the tag reference does not change the fixed-sensor coordinates.

For localization, each anchor's range offset is estimated from its mean ranging error on `random2`. The measurement standard deviation for each technology is calculated from the pooled training residuals after subtracting these offsets, using the sample standard deviation (`ddof=1`). Each value is used in both the raw-range and offset-corrected EKFs. Neither the offsets nor the filter parameters are fitted on the test takes.

The scripts print their results to the terminal. The optional `--json` argument also saves the results with the selected ground-truth version, the fixed-sensor coordinates, the floor datum and the source CSV path and SHA-256 hash. The localization output additionally records the range offsets, measurement standard deviations and number of training samples.

When using the loaders directly from Python, `roboloc_io` also defaults to corrected fixed-sensor coordinates. Call `configure_fixed_sensors("original")` to select the original survey.

Run the automated checks without downloading the measurement data:

```sh
python3 -m unittest discover -s tools -p 'test_*.py'
```

## Acknowledgments

This work was funded in part by the Xunta de Galicia under Grant ED431C 2024/18; and in part by MICIU/AEI/10.13039/501100011033 under grants PID2022-137099NB-C42 (MADDIE) and PID2025-169068NB-C31 (GEMMA); and by ERDF/EU.
