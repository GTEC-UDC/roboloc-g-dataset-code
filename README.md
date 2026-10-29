# RoboLoc-G Dataset Code

Code used to acquire and process the [RoboLoc-G v2 dataset](https://doi.org/10.5281/zenodo.15989282). The measurements and videos are distributed on Zenodo; this repository contains the associated code and some processing results. The robot control and calibration software is maintained separately in [LinuxCNC Gantry Robot System](https://github.com/GTEC-UDC/linuxcnc_gantry_robot).

## Contents

- `gantry_optitrack_alignment/`: spatial and temporal alignment of gantry and OptiTrack measurements, relative-position analysis, ground-truth generation, and diagnostic plots. The small `alignment_results/` and `relative_position_results/` directories contain results used for the released dataset.
- `linuxcnc_measurement_runner/`: trajectory generation and measurement logging on the LinuxCNC machine.
- `visualize_annotations/`: shared projection code, video annotation viewer, and reproducible original/corrected external-camera poses. See the [calibration and visualization instructions](visualize_annotations/README.md).
- `tools/`: loaders for every modality, time alignment with the ground truth, and the baseline benchmark (see [Tools](#tools) below).
- `fixed_sensor_positions/`: measurements and code reproducing the original sensor positions (uncorrected references, analytical trilateration) and the corrected positions (cubic model, nonlinear least squares). See the [measurement procedure and reproduction commands](fixed_sensor_positions/README.md).

Each directory has more detailed documentation.

## Data

The measurements and videos are available from the [RoboLoc-G v2 record on Zenodo](https://doi.org/10.5281/zenodo.15989282). They are not included here. They can be downloaded and extracted with the `scripts/download_dataset.py` script.

If no filenames are specified, the script downloads these five core archives:

- `GANTRY_LINUX_CNC.zip`
- `GANTRY_MEASUREMENTS.zip`
- `GROUND_TRUTH.zip`
- `OPTITRACK_CALIBRATION.zip`
- `OPTITRACK_MEASUREMENTS_CSV.zip`

To download and extract them run

```sh
python3 scripts/download_dataset.py --extract
```

The script saves archives, extracted files, and the dataset description in `data/roboloc-g/`, which is ignored by Git. Use `--list` to see all available files, specify Zenodo filenames to download a subset, or use `--all` for the full dataset. The `--dest` option changes the download directory.

The gantry logs of `GANTRY_MEASUREMENTS.zip` in RoboLoc-G v2 start with two rows that the logger did not write. They were added after the capture, and the positions interpolated across them do not follow the motion of the platform at the onset of the first movement. Remove them before running the other scripts:

```sh
python3 scripts/remove_added_gantry_rows.py
```

The script rewrites the files of the extracted `GANTRY_MEASUREMENTS/` directory, and changes nothing if the rows are not there.

The alignment, relative-position and ground-truth scripts use the extracted `GANTRY_MEASUREMENTS/` and `OPTITRACK_MEASUREMENTS_CSV/` directories in that location. If you download to another directory, set `ROBOLOC_G_DATA_DIR` to the directory passed to `--dest`.

Alignment, relative-position and ground-truth results are written under `gantry_optitrack_alignment/alignment_results/`, `gantry_optitrack_alignment/relative_position_results/` and `gantry_optitrack_alignment/ground_truth_results/`, respectively. The repository includes the alignment and relative-position JSON files used for the published ground truth; recalculating them overwrites these Git-tracked files. The generated ground-truth CSVs are ignored by Git.

## Tools

The `tools/` directory works on the extracted archives (`SENSORS_MEASUREMENTS_CSV.zip` is needed for the sensor streams, in addition to the five default archives).

### Time alignment with the ground truth

`roboloc_io.py` loads the ground truth and the sensor streams on the time base of the ground truth:

- ground truth (`GROUND_TRUTH/`, `GROUND_TRUTH_CORRECTED/`): Unix time in seconds, 10 Hz;
- sensor CSVs: Unix time in nanoseconds (`timestamp` column), on the same NTP time base.

The OptiTrack CSVs give seconds from the capture start written in the header, in the local time of the OptiTrack PC (Europe/Madrid). They are loaded with `gantry_optitrack_alignment/data.py`, and brought to the time base and the coordinates of the ground truth with the alignment of `gantry_optitrack_alignment/alignment_results/`: the one of `random2` (clock offset of +16.2 ms), or the one of each take (7.2 to 16.2 ms).

Units as stored: UWB `range` in millimetres, FTM `dist_est` in metres, positions in millimetres.

`align_to_ground_truth.py` writes, for every sample of a stream, the ground-truth position of the relevant body interpolated at the sample time, for UWB and FTM the reference range to the anchor and the ranging error, and for OptiTrack the distance of its position to the ground truth:

```sh
python3 tools/align_to_ground_truth.py uwb circle -o circle_uwb_gt.csv
python3 tools/align_to_ground_truth.py ftm random2 --gt corrected
python3 tools/align_to_ground_truth.py optitrack zigzag1 --body UWB_tag --per-take-alignment
```

The samples outside the ground-truth record get no position (NaN). The record of a take in motion starts at the first sample of the gantry log, about 1 s after the platform starts to move.

For OptiTrack, `--gt corrected` selects `random2_alignment_corrected.json`; the other variant uses `random2_alignment.json`. The static take uses `random2`. Requesting a missing corrected per-take alignment reports an error.

Interpolate the ground truth at each sample instead of taking the nearest ground-truth row: at the 0.33 m/s of the trajectories, the nearest 10 Hz row can be up to 17 mm away along the path.

### Ground-truth versions

- `GROUND_TRUTH/`: the logged gantry positions plus the fixed offsets of the mobile elements, without correction. Accuracy against OptiTrack, over the dynamic takes: 4.52 mm RMSE for the platform, 4.41 to 4.78 mm for the tags, 7.01 mm for the mannequin feet.
- `GROUND_TRUTH_CORRECTED/`: the same, with the platform position mapped through the position-dependent correction of the gantry (`gantry_optitrack_alignment/correction_params/2025-04-09_correction.json`), fitted on a calibration capture of 2025-04-09. It is an offline estimate of the position reached; the campaign was not acquired with the correction active. Accuracy: 2.70 mm RMSE for the platform, 3.24 to 3.79 mm for the tags, 5.22 mm for the feet. Valid only inside the calibrated region (X 300-5000 mm, Y 300-4800 mm, Z -1050 to -650 mm), which contains all the takes.

Millimeter-scale differences between methods require reference-sensitivity checks. Both variants use the corrected fixed-sensor positions in the paper's examples; the corrected platform differs from the logged one by 3.7 to 4.4 mm on average (at most 7.5 mm).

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
