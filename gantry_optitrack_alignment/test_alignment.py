"""
Test script to demonstrate the usage of the run_alignment.py program.

This script runs the alignment on a take of the dataset and shows the contents
of the JSON file that it writes.
"""

import json
import os
import subprocess
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
DATA_DIR = (
    Path(os.environ.get("ROBOLOC_G_DATA_DIR", SCRIPT_DIR.parent / "data" / "roboloc-g"))
    .expanduser()
    .resolve()
)
OUTPUT_DIR = DATA_DIR / "generated" / "alignment_tests"

DATASETS = [
    "circle",
    "random1",
    "random2",
    "zigzag1",
    "zigzag2",
    "zigzag3",
    "zigzag4",
]


def test_alignment(dataset_name: str = "circle") -> bool:
    """Test the alignment functionality with a specific dataset.

    Args:
        dataset_name: Name of the dataset to test (one of DATASETS)
    """
    # Path to the dataset files
    gantry_file = DATA_DIR / "GANTRY_MEASUREMENTS" / f"{dataset_name}_gantry.csv"
    optitrack_file = (
        DATA_DIR / "OPTITRACK_MEASUREMENTS_CSV" / f"{dataset_name}_optitrack.csv"
    )
    alignment_json_file = OUTPUT_DIR / f"alignment_params_{dataset_name}.json"

    # Check if input files exist
    if not os.path.exists(gantry_file):
        print(f"Error: Gantry file not found: {gantry_file}")
        return False

    if not os.path.exists(optitrack_file):
        print(f"Error: OptiTrack file not found: {optitrack_file}")
        return False

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    print(f"Testing alignment with {dataset_name} dataset...")
    print(f"Gantry file: {gantry_file}")
    print(f"OptiTrack file: {optitrack_file}")
    print(f"Output file: {alignment_json_file}")
    print("-" * 50)

    # Remove existing alignment file if it exists
    if os.path.exists(alignment_json_file):
        os.remove(alignment_json_file)
        print(f"Removed existing file: {alignment_json_file}")

    # Build the command
    cmd = [
        sys.executable,
        str(SCRIPT_DIR / "run_alignment.py"),
        "--gantry",
        gantry_file,
        "--optitrack",
        optitrack_file,
        "--alignment-json",
        alignment_json_file,
    ]

    try:
        result = subprocess.run(
            cmd, capture_output=True, text=True, check=True, cwd=SCRIPT_DIR
        )
        print("STDOUT:")
        print(result.stdout)
        if result.stderr:
            print("STDERR:")
            print(result.stderr)

        print(f"✅ Alignment successful for {dataset_name} dataset")

        # Check if JSON output file was created
        if os.path.exists(alignment_json_file):
            print(f"✅ Alignment parameters saved to JSON: {alignment_json_file}")
            # Load and display the JSON contents
            with open(alignment_json_file, "r") as f:
                json_data = json.load(f)

            alignment = json_data["alignment_parameters"]
            results = json_data["results"]

            print("\n📄 JSON Output Preview:")
            print("-" * 30)
            print(f"Timestamp: {json_data['metadata']['timestamp']}")
            print(f"Time offset (s): {alignment['time_offset']:.6f}")
            print(f"Rotation (rad): {alignment['rotation']}")
            print(f"Translation (mm): {alignment['translation']}")
            print(f"Mean distance error (mm): {results['mean_distance_error']:.6f}")
            print(f"Mean square error (mm^2): {results['mean_square_error']:.6f}")
            print("-" * 30)
        else:
            print("❌ Error: JSON alignment file was not created")
            return False

        return True

    except subprocess.CalledProcessError as e:
        print(f"❌ Error running alignment for {dataset_name}:")
        print(f"Return code: {e.returncode}")
        print(f"STDOUT: {e.stdout}")
        print(f"STDERR: {e.stderr}")
        return False
    except Exception as e:  # noqa: BLE001
        print(f"❌ Unexpected error: {e}")
        return False


def main():
    """Main function to test alignment with one of the datasets."""
    if len(sys.argv) > 1:
        # Test specific dataset if provided as argument
        dataset = sys.argv[1]
        if dataset in DATASETS:
            test_alignment(dataset)
        else:
            print(f"Error: Dataset '{dataset}' not found.")
            print(f"Available datasets: {', '.join(DATASETS)}")
    else:
        # Test with circle dataset by default (smallest dataset)
        print("No dataset specified, testing with 'circle' dataset...")
        print("Use: python test_alignment.py <dataset_name> to test other datasets")
        print(f"Available datasets: {', '.join(DATASETS)}")
        print()

        test_alignment("circle")


if __name__ == "__main__":
    main()
