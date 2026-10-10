import argparse
import logging
import os
from pathlib import Path

from alignment import AlignmentConfig, align_take, save_alignment_json

SCRIPT_DIR = Path(__file__).resolve().parent


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)

    parser = argparse.ArgumentParser(
        description="Run alignment of the Optitrack data with gantry data "
        "(time offset, rotation and translation)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )

    parser.add_argument(
        "--optitrack",
        type=str,
        required=True,
        help="Path to the CSV file with the Optitrack movement data",
    )

    parser.add_argument(
        "--gantry",
        type=str,
        required=True,
        help="Path to CSV file with the gantry movement data",
    )

    parser.add_argument(
        "--alignment-json",
        help="Path to save the alignment parameters in JSON format",
        type=str,
        default=None,
    )

    parser.add_argument(
        "--config",
        help="Path to the alignment configuration file",
        type=str,
        default=str(SCRIPT_DIR / "config.json"),
    )

    args = parser.parse_args()

    if os.path.exists(args.config):
        with open(args.config, "r") as f:
            config = AlignmentConfig.model_validate_json(f.read())
            print("Loaded alignment configuration from", args.config)
    else:
        config = AlignmentConfig()
        print("No alignment configuration file found. Using default configuration.")

    alignment, mean_distance_error, mean_square_error, sample_count = align_take(
        args.gantry,
        args.optitrack,
        config=config,
    )

    print("\n" + "=" * 60)
    print("ALIGNMENT RESULTS")
    print("=" * 60)
    print(f"Time offset [s]: {alignment.time_offset}")
    print(f"Rotation (x, y, z) [rad]: {alignment.rotation}")
    print(f"Translation (x, y, z) [mm]: {alignment.translation}")
    print(f"Mean distance error [mm]: {mean_distance_error:.6f}")
    print(f"Mean square error [mm^2]: {mean_square_error:.6f}")
    print(f"Input samples used: {sample_count}")
    print("=" * 60)

    if args.alignment_json:
        save_alignment_json(
            alignment,
            mean_distance_error,
            mean_square_error,
            sample_count,
            args.alignment_json,
            args.gantry,
            args.optitrack,
        )
        print(f"Alignment parameters saved to JSON: {args.alignment_json}")
