# RoboLoc-G Dataset Code

Code used to acquire and process the [RoboLoc-G v2 dataset](https://doi.org/10.5281/zenodo.15989282). The measurements and videos are distributed on Zenodo; this repository contains the associated code and some processing results. The robot control and calibration software is maintained separately in [LinuxCNC Gantry Robot System](https://github.com/GTEC-UDC/linuxcnc_gantry_robot).

## Contents

- `gantry_optitrack_alignment/`: spatial and temporal alignment of gantry and OptiTrack measurements, relative-position analysis, ground-truth generation, and diagnostic plots. The small `alignment_results/` and `relative_position_results/` directories contain results used for the released dataset.
- `linuxcnc_measurement_runner/`: trajectory generation and measurement logging on the LinuxCNC machine.
- `video_synchro_cut/`: video resampling tools and the Kdenlive project used for manual camera synchronization. Its automatic cutting scripts are retained for reference; the [video workflow notes](video_synchro_cut/README.md) say they were not used for the final clips.
- `visualize_annotations/`: tools for displaying OptiTrack annotations on video, with camera configuration files and example frames.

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

The alignment, relative-position and ground-truth scripts use the extracted `GANTRY_MEASUREMENTS/` and `OPTITRACK_MEASUREMENTS_CSV/` directories in that location. If you download to another directory, set `ROBOLOC_G_DATA_DIR` to the directory passed to `--dest`.

The repository includes the alignment and relative-position JSON files used to create the published ground truth. The scripts that recalculate them write to the same `gantry_optitrack_alignment/alignment_results/` and `gantry_optitrack_alignment/relative_position_results/` directories that subsequent scripts read. Recalculating them overwrites these Git-tracked files; use `git diff` to review any changes. Generated ground-truth CSV files are saved separately under `data/roboloc-g/generated/ground_truth_results/`, so they can be compared with the downloaded `GROUND_TRUTH/` files.
