# Gantry and OptiTrack processing

This directory contains the code used to align the gantry and OptiTrack measurements, analyze the positions of the tracked objects, and generate ground truth in both coordinate systems.

## Data and requirements

From the repository root, download and extract the two measurement archives:

```sh
python3 scripts/download_dataset.py GANTRY_MEASUREMENTS.zip OPTITRACK_MEASUREMENTS_CSV.zip --extract
```

The scripts expect the extracted directories in `data/roboloc-g/`. If you used the downloader's `--dest` option, set `ROBOLOC_G_DATA_DIR` to that destination. Processing requires Python 3 with NumPy, pandas and SciPy, and Bash for the batch scripts.

## Main scripts

From `gantry_optitrack_alignment/`, run the scripts:

```sh
bash align_captures.sh
bash analyze_relative_positions.sh
bash generate_all_ground_truth.sh
```

- `align_captures.sh` runs `run_alignment.py` on the seven moving takes. It estimates the translation and rotation that transform OptiTrack coordinates into gantry coordinates, along with the time offset between their measurements. By default, it writes one `{take}_alignment.json` per take to `data/roboloc-g/generated/alignment_results/`.

- `analyze_relative_positions.sh` runs `analyze_relative_positions.py` on all eight takes to measure each tracked object's position relative to the `Grua` reference object. It uses the committed `alignment_results/random2_alignment.json` to also express those positions in gantry coordinates. It writes one `{take}_relative_positions.json` per take to `data/roboloc-g/generated/relative_position_results/`.

- `generate_all_ground_truth.sh` runs `generate_ground_truth.py` on all eight takes. It combines the gantry trajectory with the committed relative positions from `still` and alignment from `random2`, writing `{take}_ground_truth_gantry.csv` and `{take}_ground_truth_optitrack.csv` to `data/roboloc-g/generated/ground_truth_results/`.

Output paths above are relative to the repository root. These scripts can be run independently: generating new alignment or relative-position results does not change the committed reference files used by ground-truth generation.

For individual takes, options and methodology, see [alignment](README_alignment.md), [relative-position analysis](README_relative_positions.md), [batch analysis](README_batch_analysis.md) and [ground-truth generation](README_ground_truth.md).
