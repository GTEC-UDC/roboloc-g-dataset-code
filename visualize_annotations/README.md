# Visualize captures and calibrate external cameras

The viewer overlays 3D ground-truth positions on dataset videos using the
camera configurations supplied in this repository. The final calibrations of
the two external IEGeek cameras are ready to use:

| Scene coordinates | Camera configurations |
| --- | --- |
| Corrected | [cam1](ext_cameras_calibration/corrected/Nodecam1.json), [cam2](ext_cameras_calibration/corrected/Nodecam2.json) |
| Uncorrected | [cam1](ext_cameras_calibration/original/Nodecam1.json), [cam2](ext_cameras_calibration/original/Nodecam2.json) |

No calibration step is needed to view the captures. For OptiTrack reference
videos and native measurements, see [the OptiTrack instructions](README_optitrack.md).

## Setup

Run the commands below from the dataset repository root. Create an environment
and install the packages in [requirements.txt](requirements.txt):

```sh
uv venv --python 3.13
uv pip install -r visualize_annotations/requirements.txt
source .venv/bin/activate
```

OpenCV 4.10 is pinned to reproduce the supplied pose fits.

Use `GROUND_TRUTH/` (without metrological correction) or
`GROUND_TRUTH_CORRECTED/` files, with strictly increasing Unix timestamps.
Extract the desired video archive and ground-truth archive into
[data/roboloc-g/](../data/roboloc-g/). For example,
`VIDEO_CAPTURES_CIRCLE.zip` contains the two external-camera videos of `circle`.
See the [dataset download instructions](../README.md#data).

## View external-camera videos

This command displays corrected ground truth in gantry coordinates with the
corresponding corrected camera pose:

```sh
python visualize_annotations/visualize_annotations.py \
  --video_file data/roboloc-g/VIDEO_CAPTURES/circle_cam1.mp4 \
  --ground_truth_file data/roboloc-g/GROUND_TRUTH_CORRECTED/circle_ground_truth_corrected_gantry.csv \
  --config_dir visualize_annotations/ext_cameras_calibration/corrected \
  --node_name cam1 --show_floor_points \
  --floor_points_range '0:0.5:5.3,0:0.5:5.2,-2.446801183026807'
```

For the second camera, change `cam1` to `cam2` in the video name and `--node_name`.
For ground truth without metrological correction, use
`GROUND_TRUTH/circle_ground_truth_gantry.csv` and the
[original camera configurations](ext_cameras_calibration/original/).
External-camera configurations expect gantry coordinates in metres; the viewer
converts ground-truth CSV positions from millimetres.

The optional floor grid takes `xmin:step:xmax,ymin:step:ymax[,z]`, in metres.
The example uses the corrected floor Z. If Z is omitted it defaults to zero,
the gantry coordinate plane, rather than the laboratory floor.

Playback controls:

| Key | Action |
| --- | --- |
| Space | Play or pause |
| `.` / `,` | Next / previous frame |
| `n` / `p` | Forward / back 0.5 seconds |
| `:` / `;` | Forward / back 5 seconds |
| `s` / `e` | First / last frame |
| `q` / Esc | Quit |

Use `--video_start_frame N` to start playback at original frame N. This preserves
the video's time origin and advances the annotations to the selected frame.

## Video clock and ground truth

[video_timing.json](video_timing.json) supplies each video's start time on the
GT clock, including the OptiTrack-to-gantry offset for the take. Keep this file
beside the viewer and preserve the dataset video filenames for automatic
synchronization. Both GT versions use the same timestamps. The viewer
interpolates positions at each frame time and leaves frames outside GT coverage
without annotations.

For videos not listed in the JSON, or if the JSON is absent, the first GT sample
is placed at original video frame zero. The viewer prints which timing reference
it uses.

`--time_offset SECONDS` optionally shifts the GT annotations in either case;
its default is zero. Positive values display samples later, negative values
earlier. For example, to place the first sample 0.2 seconds after the start of
a video not listed in the JSON:

```sh
python visualize_annotations/visualize_annotations.py \
  --video_file my_video.mp4 --ground_truth_file my_gt.csv \
  --config_dir my_camera_configs --node_name cam1 \
  --time_offset 0.2
```

For a trimmed copy, use a filename not listed in the JSON and adjust
`--time_offset` for its new origin. Dataset videos with their original timing
need no extra offset. `--video_start_frame` preserves the original time origin
when navigating. Video FPS are read from the file; GT timestamps determine the
interpolation, so the GT sample rate need not be constant.

## Regenerate external-camera poses

Only needed to reproduce or change the supplied calibrations:

```sh
python visualize_annotations/calibrate_ext_cameras.py original
python visualize_annotations/calibrate_ext_cameras.py corrected
```

The corrected fit also requires the extracted `OPTITRACK_CALIBRATION.zip` in
[data/roboloc-g/](../data/roboloc-g/). The commands write the two camera JSONs
and a summary of inputs and residuals under
[ext_cameras_calibration/original/](ext_cameras_calibration/original/) or
[ext_cameras_calibration/corrected/](ext_cameras_calibration/corrected/).
Use `--data-dir` or `--output-dir` to choose other locations.

[calibrate_ext_cameras.py](calibrate_ext_cameras.py) fits only the extrinsic
rotation, translation and camera position. Intrinsics, distortion and image
points remain fixed; the [input correspondences](ext_cameras_calibration/inputs/)
and their [provenance](ext_cameras_calibration/provenance.json) are included.
Corrected world points use the [fixed-sensor positions](../fixed_sensor_positions/results/corrected/positions.csv)
and the corrected OptiTrack-to-gantry alignment. Floor Z is already included in
those positions; the viewer's grid-Z option only controls the displayed grid.
Projection and pose fitting share [calibration.py](calibration.py).
