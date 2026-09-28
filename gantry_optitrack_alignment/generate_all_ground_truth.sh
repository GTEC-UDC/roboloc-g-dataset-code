#!/bin/bash

# Script to generate ground truth CSV files for all OptiTrack takes
# This script runs generate_ground_truth.py on all available takes that have
# gantry trajectory data and generates both gantry and OptiTrack coordinate files

set -e  # Exit on any error

# Configuration
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA_DIR="${ROBOLOC_G_DATA_DIR:-$SCRIPT_DIR/../data/roboloc-g}"
if [[ "$DATA_DIR" != /* ]]; then
    DATA_DIR="$PWD/$DATA_DIR"
fi
GANTRY_DIR="$DATA_DIR/GANTRY_MEASUREMENTS"
OUTPUT_DIR="$DATA_DIR/generated/ground_truth_results"
PYTHON_SCRIPT="$SCRIPT_DIR/generate_ground_truth.py"
RELATIVE_POSITIONS="$SCRIPT_DIR/relative_position_results/still_relative_positions.json"
ALIGNMENT_FILE="$SCRIPT_DIR/alignment_results/random2_alignment.json"

# Time shift configuration
# Set to "true" to convert both CSV files to OptiTrack timing (subtracts alignment time shift)
# Set to "false" to keep original gantry timestamps in both CSV files
APPLY_TIME_SHIFT="false"
#APPLY_TIME_SHIFT="true"

# Ensure we're in the correct directory
cd "$SCRIPT_DIR"

# Create output directory
mkdir -p "$OUTPUT_DIR"

echo "Starting ground truth generation for all takes..."
echo "Output directory: $OUTPUT_DIR"
echo "Using relative positions from: still take (best quality)"
echo "Using alignment from: random2 (lowest error)"
if [[ "$APPLY_TIME_SHIFT" == "true" ]]; then
    echo "Time shift mode: Applied (both CSVs converted to OptiTrack timing)"
else
    echo "Time shift mode: Not applied (both CSVs use original gantry timing)"
fi
echo "=========================================================="

# Define takes that have gantry CSV files
TAKES=("circle" "random1" "random2" "still" "zigzag1" "zigzag2" "zigzag3" "zigzag4")

# Function to generate ground truth for a single take
generate_ground_truth() {
    local take_name="$1"
    local gantry_csv="$GANTRY_DIR/${take_name}_gantry.csv"
    
    echo "Processing: $take_name"
    echo "  Gantry CSV: $gantry_csv"
    
    # Check if gantry CSV file exists
    if [[ ! -f "$gantry_csv" ]]; then
        echo "  ERROR: Gantry CSV file not found: $gantry_csv"
        return 1
    fi
    
    # Expected output files
    local gantry_output="$OUTPUT_DIR/${take_name}_ground_truth_gantry.csv"
    local optitrack_output="$OUTPUT_DIR/${take_name}_ground_truth_optitrack.csv"
    
    echo "  Expected outputs:"
    echo "    Gantry coords: $gantry_output"
    echo "    OptiTrack coords: $optitrack_output"
    
    # Build command with optional time shift flag
    local -a cmd=(
        python3 "$PYTHON_SCRIPT" "$take_name"
        --gantry-csv "$gantry_csv"
        --relative-positions "$RELATIVE_POSITIONS"
        --alignment-json "$ALIGNMENT_FILE"
        --output-dir "$OUTPUT_DIR"
        --verbose
    )
    if [[ "$APPLY_TIME_SHIFT" == "true" ]]; then
        cmd+=(--apply-time-shift)
        echo "  Time shift: Applied"
    else
        echo "  Time shift: Not applied"
    fi
    
    # Run the Python script
    echo "  Running ground truth generation..."
    if "${cmd[@]}"; then
        echo "  ✓ SUCCESS: Ground truth generated"
        
        # Check if output files were created and show their sizes
        if [[ -f "$gantry_output" && -f "$optitrack_output" ]]; then
            local gantry_size=$(du -h "$gantry_output" | cut -f1)
            local optitrack_size=$(du -h "$optitrack_output" | cut -f1)
            local gantry_lines=$(wc -l < "$gantry_output")
            local optitrack_lines=$(wc -l < "$optitrack_output")
            echo "  ✓ Gantry file: $gantry_size ($((gantry_lines-1)) data points)"
            echo "  ✓ OptiTrack file: $optitrack_size ($((optitrack_lines-1)) data points)"
        else
            echo "  ✗ ERROR: Expected output files were not created"
            return 1
        fi
    else
        echo "  ✗ ERROR: Ground truth generation failed"
        return 1
    fi
    
    echo ""
}

# Check if Python script exists
if [[ ! -f "$PYTHON_SCRIPT" ]]; then
    echo "ERROR: Python script not found: $PYTHON_SCRIPT"
    echo "Please ensure the script is in the current directory."
    exit 1
fi

# Check if required input files exist
if [[ ! -f "$RELATIVE_POSITIONS" ]]; then
    echo "ERROR: Relative positions file not found: $RELATIVE_POSITIONS"
    echo "Please run the relative position analysis first."
    exit 1
fi

if [[ ! -f "$ALIGNMENT_FILE" ]]; then
    echo "ERROR: Alignment file not found: $ALIGNMENT_FILE"
    echo "Please ensure the alignment results are available."
    exit 1
fi

# Main generation loop
failed_takes=()
successful_takes=()

for take_name in "${TAKES[@]}"; do
    if generate_ground_truth "$take_name"; then
        successful_takes+=("$take_name")
    else
        failed_takes+=("$take_name")
    fi
done



# Summary
echo "=========================================================="
echo "GROUND TRUTH GENERATION SUMMARY"
echo "=========================================================="
echo "Total takes processed: ${#TAKES[@]}"
echo "Successful: ${#successful_takes[@]}"
echo "Failed: ${#failed_takes[@]}"
if [[ "$APPLY_TIME_SHIFT" == "true" ]]; then
    echo "Time synchronization: Applied (converted to OptiTrack timing)"
else
    echo "Time synchronization: Not applied (original gantry timing)"
fi
echo ""

if [[ ${#successful_takes[@]} -gt 0 ]]; then
    echo "✓ Successful takes:"
    for take in "${successful_takes[@]}"; do
        echo "  - $take"
    done
    echo ""
fi

if [[ ${#failed_takes[@]} -gt 0 ]]; then
    echo "✗ Failed takes:"
    for take in "${failed_takes[@]}"; do
        echo "  - $take"
    done
    echo ""
fi

echo "Results saved in: $OUTPUT_DIR/"
echo ""

# List generated files
if [[ ${#successful_takes[@]} -gt 0 ]]; then
    echo "Generated files:"
    for file in "$OUTPUT_DIR"/*.csv; do
        printf '  %s (%s)\n' "$file" "$(du -h "$file" | cut -f1)"
    done
fi

echo ""
echo "Ground truth generation complete!"

# Exit with error if any takes failed
if [[ ${#failed_takes[@]} -gt 0 ]]; then
    exit 1
fi
