# Batch Relative Position Analysis

The `analyze_relative_positions.sh` script provides automated analysis of relative positions for all OptiTrack takes in the dataset.

## Features

- **Automated Processing**: Processes all 8 available OptiTrack takes automatically
- **Single Common Alignment**: Uses `random2_alignment.json` as the common alignment for all takes
- **Structured Output**: Saves results as JSON files in a dedicated directory
- **Progress Reporting**: Shows detailed progress and summary statistics
- **Error Handling**: Gracefully handles missing files and reports failures

## Usage

```bash
cd gantry_optitrack_alignment
bash analyze_relative_positions.sh
```

## Alignment Strategy

The script applies `alignment_results/random2_alignment.json` to all takes, including `still`, so the output includes both OptiTrack and gantry coordinates. The repository includes the alignment used for the released ground truth; if you recalculate it with `align_captures.sh`, this script uses the new values.

## Output

The script creates JSON files under `relative_position_results/` for each take, overwriting the files already tracked there:

- `still_relative_positions.json` - Still take (+ Gantry coordinates)
- `circle_relative_positions.json` - Circle take (+ Gantry coordinates)
- `random1_relative_positions.json` - Random1 take (+ Gantry coordinates)
- `random2_relative_positions.json` - Random2 take (+ Gantry coordinates)
- `zigzag1_relative_positions.json` - Zigzag1 take (+ Gantry coordinates)
- `zigzag2_relative_positions.json` - Zigzag2 take (+ Gantry coordinates)
- `zigzag3_relative_positions.json` - Zigzag3 take (+ Gantry coordinates)
- `zigzag4_relative_positions.json` - Zigzag4 take (+ Gantry coordinates)

## JSON Output Format

Each JSON file contains statistical analysis of relative positions:

```json
{
  "UWB_tag": {
    "mean_relative_position": {"x": -98.25, "y": -249.65, "z": -64.83},
    "distance_stats": {"mean": 276.01, "std": 0.03},
    "mean_gantry_relative_position": {"x": -240.19, "y": 117.68, "z": -68.12},
    "quality": "excellent",
    "valid_samples": 1347,
    "status": "analyzed"
  }
}
```

## Requirements

- Python 3 with required dependencies
- Valid `random2_alignment.json` file in `alignment_results/`
- Extracted OptiTrack CSV files in `../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/`

## Error Handling

The script will:
- Check for the existence of the common alignment file before starting
- Verify each input CSV file exists
- Report progress and errors for each take
- Exit with error code if any take fails
- Provide a comprehensive summary at the end

## Quality Assessment Results

Based on the analysis, the script revealed:

### Excellent Quality (Sub-millimeter precision)
- **Still take**: All objects show excellent consistency (as expected)
- **Circle, Random2**: Good tracking quality during smooth movements
- **Feet object**: Maintains excellent consistency across all takes

### Good Quality (1-5mm variation)
- **Random1, Zigzag3, Zigzag4**: Moderate variations during movement
- **Circle**: Some objects show good consistency during circular motion

### Issues Detected
- **Zigzag1, Zigzag2**: Some objects show poor tracking quality
  - UWB_tag and FTM_tag had significant position variations
  - Likely due to fast movements causing tracking difficulties
  - Feet object remained stable even during problematic takes

## Error Codes

- **Exit 0**: All takes processed successfully
- **Exit 1**: One or more takes failed processing

## Notes

- All measurements are in millimeters for consistency with alignment parameters
- The script automatically reads OptiTrack "Length Units" metadata
- Only rigid body objects are analyzed (individual markers are excluded)
- The "Grua" object is used as the reference point for all calculations

## Troubleshooting

If a take fails:
1. Check that the CSV file exists in `../data/roboloc-g/OPTITRACK_MEASUREMENTS_CSV/`
2. Verify the alignment JSON file exists in `alignment_results/`
3. Check Python dependencies are installed
4. Run individual takes with `analyze_relative_positions.py` for detailed error messages
