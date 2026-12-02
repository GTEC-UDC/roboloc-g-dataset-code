"""Remove from the gantry logs the rows that the logger did not write.

Note: this script is only for RoboLoc-G v2 (https://doi.org/10.5281/zenodo.15989282).

The files of GANTRY_MEASUREMENTS/ of RoboLoc-G v2 start with two rows that were
added after the capture, with the platform at its rest position: one at the
start of the OptiTrack capture, and one 1 s before the first logged sample. The
logger started to write about 1 s after the platform started to move, so the
positions interpolated between the second added row and the first logged sample
do not follow the real motion.

This script removes the added rows, so that each file starts at its first
logged sample. The added rows are recognised because their x and y coordinates
are written without decimals. The file of the still take has no logged samples
and is left unchanged. The other rows are copied as they are.

Examples:
    python3 scripts/remove_added_gantry_rows.py
    
    python3 scripts/remove_added_gantry_rows.py --output
    fixed_gantry_measurements
"""

import argparse
import os
from pathlib import Path

REPO_DIR = Path(__file__).resolve().parents[1]
DATA_DIR = (
    Path(os.environ.get("ROBOLOC_G_DATA_DIR", REPO_DIR / "data" / "roboloc-g"))
    .expanduser()
    .resolve()
)


def is_added_row(row: str) -> bool:
    """Whether a row of a gantry log was added after the capture."""
    _, x, y, _ = row.split(",")
    return "." not in x and "." not in y


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--input",
        type=Path,
        default=DATA_DIR / "GANTRY_MEASUREMENTS",
        help="directory with the gantry logs (default: %(default)s)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        help="directory for the fixed gantry logs (default: the input directory)",
    )
    args = parser.parse_args()

    output_dir = args.output or args.input
    output_dir.mkdir(parents=True, exist_ok=True)

    for gantry_file in sorted(args.input.glob("*_gantry.csv")):
        # The line endings of the file are kept
        with open(gantry_file, newline="") as f:
            header, *rows = f.readlines()

        added = [is_added_row(row) for row in rows]
        num_added = sum(added)

        if num_added == len(rows):
            print(f"{gantry_file.name}: no logged samples, left unchanged")
            logged_rows = rows
        elif not all(added[:num_added]):
            raise ValueError(f"{gantry_file}: added rows after the first logged sample")
        else:
            print(f"{gantry_file.name}: {num_added} of {len(rows)} rows removed")
            logged_rows = rows[num_added:]

        with open(output_dir / gantry_file.name, "w", newline="") as f:
            f.writelines([header, *logged_rows])


if __name__ == "__main__":
    main()
