#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DATA_DIR="${ROBOLOC_G_DATA_DIR:-$SCRIPT_DIR/../data/roboloc-g}"
if [[ "$DATA_DIR" != /* ]]; then
    DATA_DIR="$PWD/$DATA_DIR"
fi
GANTRY_DIR="$DATA_DIR/GANTRY_MEASUREMENTS"
OPTITRACK_DIR="$DATA_DIR/OPTITRACK_MEASUREMENTS_CSV"
OUTPUT_DIR="$DATA_DIR/generated/alignment_results"
mkdir -p "$OUTPUT_DIR"

capture_names=("circle" "random1" "random2" "zigzag1" "zigzag2" "zigzag3" "zigzag4")
fixed_time_shift="${FIXED_TIME_SHIFT:-}"
max_rotation="${MAX_ROTATION:-180}"

for capture_name in "${capture_names[@]}"; do
    gantry_file="$GANTRY_DIR/${capture_name}_gantry.csv"
    optitrack_file="$OPTITRACK_DIR/${capture_name}_optitrack.csv"
    if [[ ! -f "$gantry_file" || ! -f "$optitrack_file" ]]; then
        echo "Missing measurements for ${capture_name}: $gantry_file or $optitrack_file" >&2
        exit 1
    fi

    json_filename="${capture_name}_alignment.json"
    if [[ -n "$fixed_time_shift" ]]; then
        json_filename="${capture_name}_alignment_ts_${fixed_time_shift}.json"
    fi
    command=(
        python3 "$SCRIPT_DIR/run_alignment.py"
        --gantry "$gantry_file"
        --optitrack "$optitrack_file"
        --alignment-json "$OUTPUT_DIR/$json_filename"
        --no-remove-bad-frames
        --alignment-init "$SCRIPT_DIR/alignment_init.json"
        --max-rotation "$max_rotation"
    )
    if [[ -n "$fixed_time_shift" ]]; then
        command+=(--fix-time-shift "$fixed_time_shift")
    fi

    echo "Aligning ${capture_name}"
    "${command[@]}"
done
