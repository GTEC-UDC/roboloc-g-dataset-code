#!/bin/bash

# Script to analyze relative positions for all OptiTrack takes
# This script runs analyze_relative_positions.py on all available takes
# and saves the results as JSON files in a structured directory
#
# Uses random2_alignment.json as the common alignment for all takes

set -e  # Exit on any error

# Configuration
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA_DIR="${ROBOLOC_G_DATA_DIR:-$SCRIPT_DIR/../data/roboloc-g}"
if [[ "$DATA_DIR" != /* ]]; then
    DATA_DIR="$PWD/$DATA_DIR"
fi
OPTITRACK_DIR="$DATA_DIR/OPTITRACK_MEASUREMENTS_CSV"
ALIGNMENT_FILE="$SCRIPT_DIR/alignment_results/random2_alignment.json"
OUTPUT_DIR="$DATA_DIR/generated/relative_position_results"
SCRIPT_NAME="$SCRIPT_DIR/analyze_relative_positions.py"

# Ensure we're in the correct directory
cd "$SCRIPT_DIR"

# Create output directory
mkdir -p "$OUTPUT_DIR"

echo "Starting relative position analysis for all takes..."
echo "Output directory: $OUTPUT_DIR"
echo "Common alignment: $ALIGNMENT_FILE (lowest error)"
echo "========================================================"

# Define all available takes
TAKES=("still" "circle" "random1" "random2" "zigzag1" "zigzag2" "zigzag3" "zigzag4")

# Function to analyze a single take
analyze_take() {
    local take_name="$1"
    local csv_file="$OPTITRACK_DIR/${take_name}_optitrack.csv"
    local output_file="$OUTPUT_DIR/${take_name}_relative_positions.json"
    
    echo "Processing: $take_name"
    echo "  Input CSV: $csv_file"
    
    # Check if input file exists
    if [[ ! -f "$csv_file" ]]; then
        echo "  ERROR: CSV file not found: $csv_file"
        return 1
    fi
    
    # Build command
    local -a cmd=(python3 "$SCRIPT_NAME" "$csv_file" --output-json "$output_file")
    
    if [[ -f "$ALIGNMENT_FILE" ]]; then
        cmd+=(--alignment-json "$ALIGNMENT_FILE")
        echo "  Alignment: $ALIGNMENT_FILE (common)"
    else
        echo "  ERROR: Common alignment file not found: $ALIGNMENT_FILE"
        return 1
    fi
    
    echo "  Output: $output_file"
    
    # Run the analysis
    echo "  Running analysis..."
    if "${cmd[@]}"; then
        echo "  ✓ SUCCESS: Analysis completed"
        
        # Check if output file was created
        if [[ -f "$output_file" ]]; then
            local file_size=$(du -h "$output_file" | cut -f1)
            echo "  ✓ Output file created: $file_size"
        else
            echo "  ✗ ERROR: Output file was not created"
            return 1
        fi
    else
        echo "  ✗ ERROR: Analysis failed"
        return 1
    fi
    
    echo ""
}

# Check if common alignment file exists before starting
if [[ ! -f "$ALIGNMENT_FILE" ]]; then
    echo "ERROR: Common alignment file not found: $ALIGNMENT_FILE"
    echo "Please ensure the alignment file exists before running this script."
    exit 1
fi

# Main analysis loop
failed_takes=()
successful_takes=()

for take_name in "${TAKES[@]}"; do
    if analyze_take "$take_name"; then
        successful_takes+=("$take_name")
    else
        failed_takes+=("$take_name")
    fi
done

# Summary
echo "========================================================"
echo "ANALYSIS SUMMARY"
echo "========================================================"
echo "Total takes processed: ${#TAKES[@]}"
echo "Successful: ${#successful_takes[@]}"
echo "Failed: ${#failed_takes[@]}"
echo "Common alignment used: $ALIGNMENT_FILE"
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
    ls -lh "$OUTPUT_DIR"/*.json 2>/dev/null || echo "No JSON files found in output directory"
fi

echo ""
echo "Analysis complete!"

# Exit with error if any takes failed
if [[ ${#failed_takes[@]} -gt 0 ]]; then
    exit 1
fi
