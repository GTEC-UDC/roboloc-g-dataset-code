# View OptiTrack reference videos

Use the environment and playback controls described in the
[viewer instructions](README.md). Run the commands below from the dataset
repository root.

Extract `OPTITRACK_REF_VIDEOS_CIRCLE.zip`, `OPTITRACK_MEASUREMENTS_CSV.zip` and
`OPTITRACK_CALIBRATION.zip` into [data/roboloc-g/](../data/roboloc-g/).
Other takes use their corresponding reference-video archive.

## Native OptiTrack measurements

```sh
python visualize_annotations/visualize_annotations.py \
  --video_file data/roboloc-g/OPTITRACK_REF_VIDEOS/circle_optitrack_C11782.mp4 \
  --optitrack_file data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/circle_optitrack.csv \
  --config_dir data/roboloc-g/OPTITRACK_CALIBRATION --node_name 11782
```

For the other camera, use `C11785` in the video name and `11785` in `--node_name`.
These camera configurations and the native measurements use OptiTrack
coordinates. Units are detected from the CSV and converted to metres.

The reference video and native CSV share the take origin: video frame zero
corresponds to CSV `Frame=0, Time (Seconds)=0`. At 30 video fps and 120 Hz,
the viewer selects CSV frames 0, 4, 8, etc. This mode uses relative frame times;
it does not need the Unix-clock conversion from
[video_timing.json](video_timing.json). `--video_start_frame N` advances both
video and native annotations to original video frame N.

Optional selections:

- `--optitrack_objects Grua UWB_tag FTM_tag`: show only these bodies.
- `--show_object_markers`: also show markers belonging to selected bodies.
- `--show_unlabeled_markers`: also show unlabelled markers.
- `--optitrack_unit_conversion FACTOR`: override the conversion to metres.

For non-integer measurement/video frame-rate ratios, the native CSV loader
groups samples by video frame instead of interpolating between samples.

## Gantry-derived ground truth

Use the GT file expressed in **OptiTrack coordinates** with these camera
configurations:

```sh
python visualize_annotations/visualize_annotations.py \
  --video_file data/roboloc-g/OPTITRACK_REF_VIDEOS/circle_optitrack_C11782.mp4 \
  --ground_truth_file data/roboloc-g/GROUND_TRUTH_CORRECTED/circle_ground_truth_corrected_optitrack.csv \
  --config_dir data/roboloc-g/OPTITRACK_CALIBRATION --node_name 11782
```

For GT without metrological correction, use `GROUND_TRUTH/circle_ground_truth_optitrack.csv` instead.
Both GT versions retain Unix timestamps on the gantry clock, even though their
positions are expressed in OptiTrack coordinates. The viewer therefore uses
the video origin from [video_timing.json](video_timing.json), including the
existing time offset for the take, and interpolates the GT at
each frame time. Frames outside GT coverage have no position annotation.
See [video timing and offset](README.md#video-clock-and-ground-truth).
