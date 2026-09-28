#!/bin/bash

# Script to resample all .mkv files in each camera folder to consistent framerate

echo "=== RESAMPLING CAMERA FILES ==="

# Configuration
TARGET_FPS=25/2
CRF_VALUE=23  # Quality setting for resampling (lower = better quality)

# Function to resample files in a camera folder
resample_camera_files() {
    local cam_folder="$1"
    local resampled_dir="${cam_folder}_resampled"
    
    echo "Processing $cam_folder..."
    
    # Check if camera folder exists
    if [[ ! -d "$cam_folder" ]]; then
        echo "❌ ERROR: Camera folder '$cam_folder' not found!"
        return 1
    fi
    
    # Create directory for resampled files
    echo "Creating resampled directory: $resampled_dir"
    mkdir -p "$resampled_dir"
    
    # Get list of .mkv files and sort them chronologically
    mkv_files=($(ls "$cam_folder"/*.mkv 2>/dev/null | sort))
    
    if [[ ${#mkv_files[@]} -eq 0 ]]; then
        echo "❌ ERROR: No .mkv files found in $cam_folder"
        rmdir "$resampled_dir" 2>/dev/null
        return 1
    fi
    
    echo "Found ${#mkv_files[@]} files to resample"
    
    # Resample each file
    local success_count=0
    local failed_count=0
    
    for i in "${!mkv_files[@]}"; do
        mkv_file="${mkv_files[$i]}"
        filename=$(basename "$mkv_file" .mkv)
        resampled_file="${resampled_dir}/${filename}_resampled.mp4"
        
        printf "  [%d/%d] Resampling: %s\n" $((i+1)) ${#mkv_files[@]} "$(basename "$mkv_file")"
        
        # Check if resampled file already exists
        if [[ -f "$resampled_file" ]]; then
            echo "    ⚠️  File already exists, skipping: $(basename "$resampled_file")"
            ((success_count++))
            continue
        fi
        
        # todo: test with -vf -framerate=fps=25/2

        # Resample video to consistent framerate
        ffmpeg -i "$mkv_file" \
               -vf fps=fps="$TARGET_FPS" \
               -c:v libx264 \
               -crf "$CRF_VALUE" \
               -c:a aac \
               -b:a 128k \
               -y \
               "$resampled_file" \
               -loglevel error
        
        if [[ $? -eq 0 ]]; then
            ((success_count++))
            echo "    ✅ Resampled successfully"
            echo "    📏 Size: $(du -h "$resampled_file" | cut -f1)"
        else
            ((failed_count++))
            echo "    ❌ ERROR: Failed to resample $(basename "$mkv_file")"
        fi
    done
    
    echo "Summary for $cam_folder:"
    echo "  ✅ Successfully resampled: $success_count files"
    if [[ $failed_count -gt 0 ]]; then
        echo "  ❌ Failed to resample: $failed_count files"
    fi
    echo "  📁 Output directory: $resampled_dir"
    echo
}

# Process all camera folders
for cam in cam1 cam2 cam3 cam4; do
    resample_camera_files "$cam"
done

echo "=== RESAMPLING COMPLETED ==="
echo "Resampled directories created:"
for cam in cam1 cam2 cam3 cam4; do
    resampled_dir="${cam}_resampled"
    if [[ -d "$resampled_dir" ]]; then
        file_count=$(ls "$resampled_dir"/*.mp4 2>/dev/null | wc -l)
        total_size=$(du -sh "$resampled_dir" 2>/dev/null | cut -f1)
        echo "  ✅ $resampled_dir ($file_count files, $total_size)"
    else
        echo "  ❌ $resampled_dir (FAILED)"
    fi
done

echo
echo "All videos have been resampled to ${TARGET_FPS} fps."
echo "Original files remain unchanged in their respective cam folders."
echo "Resampled files are saved in cam{number}_resampled directories." 