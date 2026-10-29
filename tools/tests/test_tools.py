"""Regressions for selecting the matching OptiTrack alignment."""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import pandas as pd

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))
import roboloc_io as rio


@unittest.skipUnless((rio.DATA_DIR / "OPTITRACK_MEASUREMENTS_CSV/random2_optitrack.csv").exists(),
                     "dataset not downloaded")
class AlignmentTests(unittest.TestCase):
    def run_alignment(self, *args):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "aligned.csv"
            result = subprocess.run([sys.executable, str(TOOLS / "align_to_ground_truth.py"),
                                     *args, "-o", str(path)], capture_output=True, text=True)
            samples = pd.read_csv(path) if path.exists() else None
        return result, samples

    def test_corrected_ground_truth_uses_matching_alignment(self):
        result, samples = self.run_alignment("optitrack", "random2", "--gt", "corrected")
        self.assertEqual(result.returncode, 0, result.stderr)
        residual = samples["position_error_mm"].dropna()
        residual = residual[residual < 15]
        alignment = json.loads((rio.REPO_DIR / "gantry_optitrack_alignment/alignment_results/"
                                "random2_alignment_corrected.json").read_text())
        self.assertAlmostEqual(float(np.sqrt(np.mean(residual**2))),
                               float(np.sqrt(alignment["results"]["mean_square_error"])), places=3)

    def test_missing_corrected_per_take_alignment_is_explicit(self):
        result, _ = self.run_alignment("optitrack", "circle", "--gt", "corrected", "--per-take-alignment")
        self.assertEqual(result.returncode, 2)
        self.assertIn("No matching alignment", result.stderr)

    def test_still_falls_back_to_reference_alignment(self):
        result, samples = self.run_alignment("optitrack", "still", "--per-take-alignment")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("using random2", result.stdout)
        self.assertTrue(samples["position_error_mm"].notna().any())


if __name__ == "__main__":
    unittest.main()
