#!/usr/bin/bash

CONDA_PATH=$(conda info --base)
source $CONDA_PATH/etc/profile.d/conda.sh
conda activate ivry

capture_names=("circle" "random1" "random2" "zigzag1" "zigzag2" "zigzag3" "zigzag4")

#fixed_time_shift=0
max_rotation=180

for capture_name in "${capture_names[@]}"; do

    other_args=""

    # Check if time_shift is set
    if [ -z "$fixed_time_shift" ]; then
        echo "Aligning ${capture_name} with max rotation ${max_rotation} and searching for the best time offset"
        json_filename="${capture_name}_alignment.json"
    else
        echo "Aligning ${capture_name} with fixed time shift ${fixed_time_shift} and max rotation ${max_rotation}"
        other_args="--fix-time-shift $fixed_time_shift"
        json_filename="${capture_name}_alignment_ts_${fixed_time_shift}.json"
    fi

    python run_alignment.py \
        --gantry ../dataset/gantry_measurements/${capture_name}_gantry.csv \
        --optitrack ../dataset/OptiTrack/${capture_name}_optitrack.csv \
        --alignment-json $json_filename \
        --no-remove-bad-frames \
        --alignment-init alignment_init.json \
        --max-rotation $max_rotation \
        $other_args

    echo

done
