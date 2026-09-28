# Batch Relative Position Analysis

The `analyze_relative_positions.sh` script provides automated analysis of relative positions for all OptiTrack takes in the dataset.

## Features

- **Automated Processing**: Processes all 8 available OptiTrack takes automatically
- **Single Common Alignment**: Uses `random2_alignment.json` as the common alignment for all takes (except still) since it has the lowest error
- **Structured Output**: Saves results as JSON files in a dedicated directory
- **Progress Reporting**: Shows detailed progress and summary statistics
- **Error Handling**: Gracefully handles missing files and reports failures

## Usage

```bash
cd gantry_optitrack_alignment
./analyze_relative_positions.sh
```

## Alignment Strategy

The script uses a **single common alignment** approach:
- **Still take**: OptiTrack coordinates only (no alignment needed)
- **All other takes**: Uses `random2_alignment.json` as the common alignment
- **Rationale**: The random2 alignment has the lowest error and provides consistent coordinate transformation across all takes

## Output

The script creates a `relative_position_results/` directory containing JSON files for each take:

- `still_relative_positions.json` - Still take (OptiTrack coordinates only)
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
  "metadata": {
    "analysis_timestamp": "2025-01-XX XX:XX:XX",
    "reference_object": "Grua",
    "coordinate_systems": ["optitrack", "gantry"],
    "units": "millimeters"
  },
  "objects": {
    "UWB_tag": {
      "status": "analyzed",
      "optitrack": {
        "mean_distance": 150.2,
        "std_distance": 2.1,
        "mean_position": [x, y, z],
        "std_position": [sx, sy, sz]
      },
      "gantry": {
        "mean_distance": 149.8,
        "std_distance": 1.9,
        "mean_position": [x, y, z],
        "std_position": [sx, sy, sz]
      }
    }
  }
}
```

## Requirements

- Python 3 with required dependencies
- Valid `random2_alignment.json` file in `alignment_results/`
- OptiTrack CSV files in `../dataset/OptiTrack/`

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
1. Check that the CSV file exists in `../dataset/OptiTrack/`
2. Verify the alignment JSON file exists in `alignment_results/`
3. Check Python dependencies are installed
4. Run individual takes with `analyze_relative_positions.py` for detailed error messages 