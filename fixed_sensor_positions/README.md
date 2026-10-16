# Fixed sensor positions

This directory contains the measurements and code used to determine the twelve
fixed radio sensor positions in the gantry coordinate system. It reproduces two
procedures:

| Version | Gantry reference coordinates | Horizontal trilateration |
|---|---|---|
| `original` | Recorded coordinates, without correction | Analytical |
| `corrected` | Coordinates corrected with the cubic calibration model | Nonlinear least squares |

## Measurement procedure

1. **Establish four floor references.** A plumb bob was attached to the gantry's
   Z-axis lead screw. The gantry was positioned above each of four marked floor
   points, a–d, until the plumb bob coincided with the mark. The recorded gantry
   X/Y coordinates defined that reference. The platform was at nominal
   **Z = −900 mm** for all four marks; this is its marking position, not the
   height of the floor.
2. **Project each fixed sensor onto the floor.** A plumb bob was used to mark
   the vertical projection of each sensor. Horizontal distances were measured
   between that projection and three of the four references. Each measurement
   row therefore contains three distances and one empty cell.
3. **Determine X/Y by trilateration.** The sensor's floor projection is found
   from those three distances and the reference coordinates. The planar model
   identifies its X/Y with the X/Y of the sensor above it.
4. **Measure heights above the floor.** A laser was used to measure either the
   sensor height directly or the height of its support bar. For sensors on the
   bar, the corresponding mounting offset is added to the bar height.
5. **Express height as gantry Z.** The vertical coordinate is calculated as
   `Z = floor_Z + height_above_floor`. The original procedure uses a constant
   floor datum of **−2445 mm**. The corrected procedure uses the Z coordinate
   of the OptiTrack origin from the corrected alignment: **−2446.801183 mm**.
   The horizontal trilateration does not determine Z.
   This model treats floor distances as distances in the gantry X/Y plane and
   heights as increments along gantry Z; it does not reconstruct floor tilt.

## Input measurements

- [`inputs/reference_points.csv`](inputs/reference_points.csv): four recorded
  gantry X/Y reference positions in **mm**, ordered a, b, c, d.
- [`inputs/measurements.csv`](inputs/measurements.csv): the three measured floor
  distances per sensor in **cm**. Columns A–D correspond to references a–d.
- [`inputs/heights.txt`](inputs/heights.txt): measured heights and offsets in
  **cm**. AOP has a direct height; FTM,
  ISK_0, ISK_1 and the three upper UWB sensors use the bar height plus their
  offsets. UWB_685A and UWB_6867 use their individually recorded base heights.

The corrected procedure uses the adopted calibration capture of 2025-04-09,
stored in
[`2025-04-09_correction.json`](../gantry_optitrack_alignment/correction_params/2025-04-09_correction.json).
It maps each nominal gantry position `(X, Y, −900)` to the estimated physical
position reached, using degree three in X/Y and degree one in Z. All four
reference positions lie inside its calibrated volume. Only their corrected
X/Y enter the horizontal trilateration; the physical distances stay unchanged.

## Reproduce the original positions

From the dataset repository root, with NumPy and SciPy available:

```sh
python fixed_sensor_positions/calculate_positions.py original
```

This uses the uncorrected reference X/Y and the analytical method used for the
early dataset versions. The equations `||p − r_i||² = d_i²` are subtracted to
eliminate the quadratic terms in the unknown position, yielding a 2×2 linear
system. Results are written to **`results/original/`** at full numerical precision.

## Reproduce the corrected positions

Use the environment containing the
[alignment/calibration dependencies](../gantry_optitrack_alignment/requirements.txt):

```sh
python fixed_sensor_positions/calculate_positions.py corrected
```

This corrects the reference positions with the cubic model, then estimates each
sensor's X/Y by minimizing `sum_i (||p − r_i|| − d_i)²`. The fit uses SciPy's
unweighted Levenberg–Marquardt method, initialized with the analytical solution.
This directly fits the measured distances when the three circles do not have a
common intersection. Results are written to **`results/corrected/`**.

For Z, the command reads `alignment_parameters.translation[2]` from
[`random2_alignment_corrected.json`](../gantry_optitrack_alignment/alignment_results/random2_alignment_corrected.json).
In this alignment, `p_gantry = R p_optitrack + t`, so the transformed origin
is `t`. We assume a constant floor Z equal to its Z component, retaining the
measured sensor heights above the floor. Relative to the original datum,
all twelve sensors move **−1.801183 mm in Z**. No polynomial correction is
applied to the height measurements.

Both procedures retain cm internally in the solver to match the original
numerical scaling and convert their outputs to mm. The gantry polynomial is
applied to the four reference positions, not directly to the fixed sensors or
the floor.

For either command, `--output-dir PATH` selects another output directory and
`--floor-z-mm VALUE` selects a different constant floor datum. Changing that
datum adds the same Z offset to all sensors and does not change X/Y or the
distance residuals. `--alignment PATH` selects the corrected alignment used for
the default floor datum; it is not read by `original` or when `--floor-z-mm`
is specified. The corrected command also accepts `--correction PATH` for
a cubic calibration JSON and checks that the marking positions are inside its
calibrated region. `--reference-z-mm` specifies the nominal marking Z.

## Output files

Each version directory contains:

- **`positions.csv`:** twelve sensor positions (`x_mm`, `y_mm`, `z_mm`), heights
  above the floor, references used and per-sensor RMS distance residuals.
- **`reference_points.csv`:** the four reference XYZ coordinates used by that
  procedure. Z describes the platform during marking, not the floor marks.
- **`distance_residuals.csv`:** 36 measured and fitted distances, with residuals
  defined as fitted minus measured, all in mm.
- **`summary.json`:** procedure, floor datum, marking Z, metric definitions,
  floor-datum source, input/code/calibration/alignment hashes and software versions.

For sensor s, its three distance residuals give
`R_s = sqrt(sum_i e_si² / 3)`. The summary reports the mean and maximum of the
twelve `R_s` values, the global distance RMSE `sqrt(sum_si e_si² / 36)` and the
largest absolute distance residual. These quantify the consistency of the fit
to the measured distances, rather than independently measured position errors.
