# Gantry and OptiTrack processing

This directory contains the code used to align the gantry and OptiTrack measurements, analyze the positions of the tracked objects, and generate ground truth in both coordinate systems.

## Data and requirements

From the repository root, download and extract the two measurement archives:

```sh
python3 scripts/download_dataset.py GANTRY_MEASUREMENTS.zip OPTITRACK_MEASUREMENTS_CSV.zip --extract
python3 scripts/remove_added_gantry_rows.py
```

The second command removes the rows that were added at the start of the gantry logs of RoboLoc-G v2 (see the README of the repository).

The scripts expect the extracted directories in `data/roboloc-g/`. If you used the downloader's `--dest` option, set `ROBOLOC_G_DATA_DIR` to that destination. Processing requires Python 3 with NumPy, pandas, SciPy and pydantic, and Bash for the batch scripts.

`data.py` is a copy of the file with the same name in `calibration/src/` of the [linuxcnc_gantry_robot](https://github.com/GTEC-UDC/linuxcnc_gantry_robot) repository, which contains the calibration of the gantry (`run_calibration.py`) and its other scripts.

`alignment.py` holds the functions shared by the scripts of this directory: `align_take` fits the alignment of a take, and `save_alignment_json` and `load_alignment` write and read the files of `alignment_results/`.

## Main scripts

From `gantry_optitrack_alignment/`, run the scripts in this order to recalculate the results:

```sh
bash align_captures.sh
bash analyze_relative_positions.sh
bash generate_all_ground_truth.sh
```

- `align_captures.sh` runs `run_alignment.py` on the seven moving takes. It estimates the translation and rotation that transform OptiTrack coordinates into gantry coordinates, along with the time offset between their measurements. It writes one `{take}_alignment.json` per take to `alignment_results/`.

- `analyze_relative_positions.sh` runs `analyze_relative_positions.py` on all eight takes to measure each tracked object's position relative to the `Grua` reference object. It reads `alignment_results/random2_alignment.json` to also express those positions in gantry coordinates, then writes one `{take}_relative_positions.json` per take to `relative_position_results/`.

- `generate_all_ground_truth.sh` runs `generate_ground_truth.py` on all eight takes. It combines the gantry trajectory with `relative_position_results/still_relative_positions.json` and `alignment_results/random2_alignment.json`, writing `{take}_ground_truth_gantry.csv` and `{take}_ground_truth_optitrack.csv` to `ground_truth_results/`.

All three result directories are inside `gantry_optitrack_alignment/`. The repository already includes the alignment and relative-position JSON files used for the published ground truth, so the last script can also run on its own. Running the first two scripts overwrites those Git-tracked JSON files; check `git diff` to review any changes. `ground_truth_results/` is ignored by Git.

For individual takes, options and methodology, see [alignment](README_alignment.md), [relative-position analysis](README_relative_positions.md), [batch analysis](README_batch_analysis.md) and [ground-truth generation](README_ground_truth.md).
