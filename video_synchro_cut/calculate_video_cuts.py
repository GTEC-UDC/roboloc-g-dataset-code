#!/usr/bin/env python3
import re

def parse_mmss_to_seconds(time_str):
    """Convert MM:SS.mmm to total seconds"""
    if ':' in time_str:
        parts = time_str.split(':')
        minutes = int(parts[0])
        seconds = float(parts[1])
        return minutes * 60 + seconds
    else:
        return float(time_str)

def seconds_to_ffmpeg_format(seconds):
    """Convert seconds to HH:MM:SS.mmm format for ffmpeg"""
    hours = int(seconds // 3600)
    minutes = int((seconds % 3600) // 60)
    secs = seconds % 60
    return f"{hours:02d}:{minutes:02d}:{secs:06.3f}"

# OptiTrack capture data
captures_data = {
    'circle': {
        'duration': 56.167,
        'start_times': {
            'cam1': '0:53.696',
            'cam2': '1:12.332', 
            'cam3': '9:25.315',
            'cam4': '0:18.807'
        }
    },
    'zigzag1': {
        'duration': 113.758,
        'start_times': {
            'cam1': '4:24.144',
            'cam2': '4:42.780',
            'cam3': '12:55.763',
            'cam4': '3:49.255'
        }
    },
    'random1': {
        'duration': 214.508,
        'start_times': {
            'cam1': '11:57.140',
            'cam2': '12:15.776',
            'cam3': '20:28.759',
            'cam4': '11:22.251'
        }
    },
    'zigzag2': {
        'duration': 91.833,
        'start_times': {
            'cam1': '23:07.108',
            'cam2': '23:25.744',
            'cam3': '31:38.727',
            'cam4': '22:32.219'
        }
    },
    'zigzag3': {
        'duration': 128.158,
        'start_times': {
            'cam1': '25:31.726',
            'cam2': '25:50.362',
            'cam3': '34:03.345',
            'cam4': '24:56.837'
        }
    },
    'random2': {
        'duration': 172.5,
        'start_times': {
            'cam1': '30:55.786',
            'cam2': '31:14.422',
            'cam3': '39:27.405',
            'cam4': '30:20.897'
        }
    }
}

print("=== GENERATING VIDEO CUT TIMES ===\n")

# Generate cut times file
output_lines = []
output_lines.append("# Video cut times for OptiTrack captures")
output_lines.append("# Format: output_filename start_time duration")
output_lines.append("# Use with: ffmpeg -i input.mp4 -ss start_time -t duration output_filename")
output_lines.append("")

for capture_name, data in captures_data.items():
    output_lines.append(f"# === {capture_name.upper()} CAPTURE ===")
    
    duration_ffmpeg = seconds_to_ffmpeg_format(data['duration'])
    
    for cam in ['cam1', 'cam2', 'cam3', 'cam4']:
        start_time_str = data['start_times'][cam]
        start_seconds = parse_mmss_to_seconds(start_time_str)
        start_time_ffmpeg = seconds_to_ffmpeg_format(start_seconds)
        
        output_filename = f"{capture_name}_{cam}.mp4"
        
        output_lines.append(f"{output_filename} {start_time_ffmpeg} {duration_ffmpeg}")
        
        print(f"{capture_name} - {cam}:")
        print(f"  Start: {start_time_ffmpeg}")
        print(f"  Duration: {duration_ffmpeg}")
        print(f"  Output: {output_filename}")
        print()
    
    output_lines.append("")

# Write to file
with open('video_cut_times.txt', 'w') as f:
    f.write('\n'.join(output_lines))

print("✅ Cut times saved to 'video_cut_times.txt'")
print("\nExample bash script usage:")
print("while read -r output_name start_time duration; do")
print("  [[ $output_name =~ ^#.*$ ]] && continue  # Skip comments")
print("  [[ -z $output_name ]] && continue        # Skip empty lines")
print("  ffmpeg -i \\$INPUT_VIDEO -ss \\$start_time -t \\$duration \\$OUTPUT_DIR/\\$output_name")
print("done < video_cut_times.txt")
