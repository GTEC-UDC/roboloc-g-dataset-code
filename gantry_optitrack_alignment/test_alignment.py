"""
Test script to demonstrate the usage of the new run_alignment.py program.

This script shows how to use the alignment-only functionality with different datasets
and test the new features: fixed time shift and maximum rotation constraints.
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


def test_alignment(dataset_name: str = "circle", extra_args: list | None = None):
    """Test the alignment functionality with a specific dataset.

    Args:
        dataset_name: Name of the dataset to test (circle, random1, random2, zigzag1, zigzag2, zigzag3)
        extra_args: Additional command-line arguments to pass to run_alignment.py
    """
    # Path to the dataset files
    gantry_file = DATA_DIR / "GANTRY_MEASUREMENTS" / f"{dataset_name}_gantry.csv"
    optitrack_file = (
        DATA_DIR / "OPTITRACK_MEASUREMENTS_CSV" / f"{dataset_name}_optitrack.csv"
    )

    # Generate unique output files based on extra args
    suffix = (
        "_".join(extra_args).replace("-", "").replace(".", "_")
        if extra_args
        else "default"
    )
    alignment_file = OUTPUT_DIR / f"alignment_params_{dataset_name}_{suffix}.npy"
    alignment_json_file = OUTPUT_DIR / f"alignment_params_{dataset_name}_{suffix}.json"

    # Check if input files exist
    if not os.path.exists(gantry_file):
        print(f"Error: Gantry file not found: {gantry_file}")
        return False

    if not os.path.exists(optitrack_file):
        print(f"Error: OptiTrack file not found: {optitrack_file}")
        return False

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    print(f"Testing alignment with {dataset_name} dataset...")
    if extra_args:
        print(f"Extra arguments: {' '.join(extra_args)}")
    print(f"Gantry file: {gantry_file}")
    print(f"OptiTrack file: {optitrack_file}")
    print(f"Output files: {alignment_file}, {alignment_json_file}")
    print("-" * 50)

    # Remove existing alignment files if they exist
    for file_to_remove in [alignment_file, alignment_json_file]:
        if os.path.exists(file_to_remove):
            os.remove(file_to_remove)
            print(f"Removed existing file: {file_to_remove}")

    # Build the command
    cmd = [
        sys.executable,
        str(SCRIPT_DIR / "run_alignment.py"),
        "--gantry",
        gantry_file,
        "--optitrack",
        optitrack_file,
        "--alignment",
        alignment_file,
        "--alignment-json",
        alignment_json_file,
        "--alignment-init",
        str(SCRIPT_DIR / "alignment_init.json"),
    ]

    # Add extra arguments if provided
    if extra_args:
        cmd.extend(extra_args)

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

        # Check if numpy output file was created
        if os.path.exists(alignment_file):
            print(f"✅ Alignment parameters saved to: {alignment_file}")
            # Load and display the parameters
            import numpy as np

            params = np.load(alignment_file)
            print(f"NumPy parameters: {params}")
            print(f"Translation (x,y,z): {params[:3]}")
            print(f"Rotation (x,y,z) [degrees]: {np.degrees(params[3:6])}")
            print(f"Time shift: {params[6]} seconds")
        else:
            print("❌ Error: Alignment file was not created")
            return False

        # Check if JSON output file was created
        if os.path.exists(alignment_json_file):
            print(f"✅ Alignment parameters saved to JSON: {alignment_json_file}")
            # Load and display the JSON contents
            with open(alignment_json_file, "r") as f:
                json_data = json.load(f)

            print("\n📄 JSON Output Preview:")
            print("-" * 30)
            print(f"Timestamp: {json_data['metadata']['timestamp']}")
            print(
                f"Translation (mm): x={json_data['alignment_parameters']['translation']['x_shift_mm']:.6f}, "
                f"y={json_data['alignment_parameters']['translation']['y_shift_mm']:.6f}, "
                f"z={json_data['alignment_parameters']['translation']['z_shift_mm']:.6f}"
            )
            print(
                f"Rotation (deg): x={json_data['alignment_parameters']['rotation']['x_rotation_deg']:.6f}, "
                f"y={json_data['alignment_parameters']['rotation']['y_rotation_deg']:.6f}, "
                f"z={json_data['alignment_parameters']['rotation']['z_rotation_deg']:.6f}"
            )
            print(
                f"Time shift (s): {json_data['alignment_parameters']['time_shift']['t_shift_seconds']:.6f}"
            )
            print(f"Final MSE error: {json_data['results']['final_mse_error']:.6f}")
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


def test_fixed_time_shift(dataset_name: str = "circle"):
    """Test alignment with fixed time shift."""
    print(f"\n🔒 Testing fixed time shift with {dataset_name} dataset")
    print("=" * 60)
    return test_alignment(dataset_name, ["--fix-time-shift", "-5.0"])


def test_max_rotation(dataset_name: str = "circle"):
    """Test alignment with maximum rotation constraint."""
    print(f"\n📐 Testing maximum rotation constraint with {dataset_name} dataset")
    print("=" * 60)
    return test_alignment(dataset_name, ["--max-rotation", "10.0"])


def test_combined_constraints(dataset_name: str = "circle"):
    """Test alignment with both fixed time shift and maximum rotation."""
    print(f"\n🔒📐 Testing combined constraints with {dataset_name} dataset")
    print("=" * 60)
    return test_alignment(
        dataset_name, ["--fix-time-shift", "-8.0", "--max-rotation", "5.0"]
    )


def main():
    """Main function to test alignment with different datasets and options."""
    print("Testing the new alignment-only functionality (with JSON output)")
    print("=" * 60)

    # Available datasets
    datasets = [
        "circle",
        "random1",
        "random2",
        "zigzag1",
        "zigzag2",
        "zigzag3",
        "zigzag4",
    ]

    if len(sys.argv) > 1:
        # Test specific dataset if provided as argument
        dataset = sys.argv[1]
        if dataset in datasets:
            # Test different scenarios with the specified dataset
            print(f"Testing all alignment scenarios with '{dataset}' dataset...")

            # 1. Standard alignment
            print(f"\n🎯 Testing standard alignment with {dataset} dataset")
            print("=" * 60)
            success1 = test_alignment(dataset)

            # 2. Fixed time shift
            success2 = test_fixed_time_shift(dataset)

            # 3. Maximum rotation constraint
            success3 = test_max_rotation(dataset)

            # 4. Combined constraints
            success4 = test_combined_constraints(dataset)

            # Summary
            print("\n" + "=" * 60)
            print("TEST SUMMARY")
            print("=" * 60)
            print(f"Standard alignment: {'✅ PASS' if success1 else '❌ FAIL'}")
            print(f"Fixed time shift: {'✅ PASS' if success2 else '❌ FAIL'}")
            print(f"Max rotation constraint: {'✅ PASS' if success3 else '❌ FAIL'}")
            print(f"Combined constraints: {'✅ PASS' if success4 else '❌ FAIL'}")

        elif dataset == "help":
            print("Available test modes:")
            print(
                "  python test_alignment.py [dataset]     - Test all scenarios with dataset"
            )
            print(
                "  python test_alignment.py               - Test standard alignment with circle"
            )
            print()
            print("Available datasets:", ", ".join(datasets))
            print()
            print("Test scenarios:")
            print("  1. Standard alignment (optimize all 7 parameters)")
            print("  2. Fixed time shift (optimize 6 parameters, fix time shift)")
            print("  3. Maximum rotation constraint (limit rotation angles)")
            print("  4. Combined constraints (fixed time + max rotation)")
        else:
            print(f"Error: Dataset '{dataset}' not found.")
            print(f"Available datasets: {', '.join(datasets)}")
            print("Use 'help' for more information")
    else:
        # Test with circle dataset by default (smallest dataset)
        print("No dataset specified, testing with 'circle' dataset...")
        print("Use: python test_alignment.py <dataset_name> to test other datasets")
        print("Use: python test_alignment.py help for more information")
        print(f"Available datasets: {', '.join(datasets)}")
        print()

        # Just test standard alignment
        test_alignment("circle")


if __name__ == "__main__":
    main()
