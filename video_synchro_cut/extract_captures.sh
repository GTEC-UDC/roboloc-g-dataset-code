#!/bin/bash

# Configuration
OUTPUT_DIR="dataset_clips"
FRAME_RATE=12.5
CRF_VALUE=23
CUT_TIMES_FILE="${1:-video_cut_times.txt}"

# Input video files for each camera
declare -A INPUT_VIDEOS
INPUT_VIDEOS["cam1"]="cam1_concat.mp4"
INPUT_VIDEOS["cam2"]="cam2_concat.mp4"
INPUT_VIDEOS["cam3"]="cam3_concat.mp4"
INPUT_VIDEOS["cam4"]="cam4_concat.mp4"

# Create output directory if it doesn't exist
mkdir -p "$OUTPUT_DIR"

echo "=== VIDEO EXTRACTION STARTED ==="
echo "Output directory: $OUTPUT_DIR"
echo "Frame rate: $FRAME_RATE fps"
echo "CRF value: $CRF_VALUE"
echo

# Read the cut times file and process each line
while read -r output_name start_time duration; do
    # Skip comments and empty lines
    [[ $output_name =~ ^#.*$ ]] && continue
    [[ -z $output_name ]] && continue
    
    # Extract camera name from output filename (e.g., "circle_cam1.mp4" -> "cam1")
    if [[ $output_name =~ _cam([1-4])\.mp4$ ]]; then
        cam_num="${BASH_REMATCH[1]}"
        cam_key="cam${cam_num}"
        input_video="${INPUT_VIDEOS[$cam_key]}"
        
        echo "Processing: $output_name"
        echo "  Input: $input_video"
        echo "  Start: $start_time"
        echo "  Duration: $duration"
        
        # Check if input video exists
        if [[ ! -f "$input_video" ]]; then
            echo "  ❌ ERROR: Input video '$input_video' not found!"
            continue
        fi
        
        # Run ffmpeg with -t duration flag
        echo "  Running: ffmpeg -y -nostdin -i \"$input_video\" -ss \"$start_time\" -t \"$duration\" -vf fps=\"$FRAME_RATE\" -c:v libx264 -crf \"$CRF_VALUE\" -c:a copy \"$OUTPUT_DIR/$output_name\""
        ffmpeg -y -nostdin -i "$input_video" \
               -ss "$start_time" \
               -t "$duration" \
               -vf fps="$FRAME_RATE" \
               -c:v libx264 \
               -crf "$CRF_VALUE" \
               -an  \
               "$OUTPUT_DIR/$output_name" \
               -loglevel error
        
        # use -c:a copy to copy the audio

        if [[ $? -eq 0 ]]; then
            echo "  ✅ Successfully created: $OUTPUT_DIR/$output_name"
        else
            echo "  ❌ ERROR: Failed to process $output_name"
        fi
        echo
    else
        echo "❌ ERROR: Invalid filename format: $output_name"
    fi
    
done < "$CUT_TIMES_FILE"

echo "=== PROCESS COMPLETED ==="
echo "Check the '$OUTPUT_DIR' directory for extracted video clips." 