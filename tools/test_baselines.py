"""Small baseline checks without downloading the measurement archives.

Run: python3 -m unittest discover -s tools -p 'test_*.py'
"""

import unittest
from unittest.mock import patch

import numpy as np
import pandas as pd

import baseline_localization as baseline
import roboloc_io as rio


class BaselineTests(unittest.TestCase):
    def tearDown(self):
        rio.configure_fixed_sensors()

    def test_survey_versions_and_reference_ranges(self):
        mapping = rio.ANCHORS_MM
        for version in ("original", "corrected"):
            metadata = rio.configure_fixed_sensors(version)
            expected = pd.read_csv(rio.REPO_DIR / metadata["source"])
            self.assertIs(mapping, rio.ANCHORS_MM)
            self.assertEqual(set(mapping), rio.SENSOR_NAMES)
            for row in expected.itertuples():
                np.testing.assert_array_equal(mapping[row.sensor], [row.x_mm, row.y_mm, row.z_mm])
            position = np.array([mapping["UWB_685A"]]) + [3000, 4000, 0]
            np.testing.assert_allclose(rio.reference_range(position, "UWB_685A"), [5])
        self.assertNotEqual(
            rio.configure_fixed_sensors("original")["sha256"],
            rio.configure_fixed_sensors("corrected")["sha256"],
        )
        with self.assertRaises(ValueError):
            rio.configure_fixed_sensors("unknown")

    def test_invalid_survey_does_not_replace_geometry(self):
        path = rio.REPO_DIR / "fixed_sensor_positions/results/corrected/positions.csv"
        valid = pd.read_csv(path)
        before = dict(rio.ANCHORS_MM)
        duplicate = pd.concat([valid, valid.iloc[:1]])
        nonfinite = valid.copy()
        nonfinite.loc[0, "x_mm"] = np.nan
        floor = valid.copy()
        floor.loc[0, "height_above_floor_mm"] += 1
        for invalid in (duplicate, valid.iloc[1:], nonfinite, floor):
            with patch.object(rio.pd, "read_csv", return_value=invalid):
                with self.assertRaises(ValueError):
                    rio.configure_fixed_sensors()
            self.assertEqual(before, rio.ANCHORS_MM)

    def test_training_sigma_is_offset_centered_for_both_technologies(self):
        ranges = pd.DataFrame({
            "anchor": ["a", "a", "b", "b", "a"],
            "range_m": [2., 4., 5., 9., 100.],
            "reference_range_m": [1., 1., 1., 1., 1.],
            "gt_valid": [True, True, True, True, False],
        })
        with patch.object(baseline, "load_ranges", return_value=ranges):
            for tech in ("uwb", "ftm"):
                offsets, sigma = baseline.fit_range_offsets(tech, "corrected")
                self.assertEqual(offsets, {"a": 2., "b": 6.})
                self.assertAlmostEqual(sigma, np.std([-1., 1., -2., 2.], ddof=1))
            with patch.object(baseline, "take_errors", return_value=np.array([1.])) as track:
                result = baseline.run("corrected")
            self.assertEqual(len(result["methods"]), 5)
            self.assertTrue(all(len(method.technologies) == 1 for method in baseline.METHODS.values()))
            for call in track.call_args_list:
                self.assertEqual(call.args[-1], {"uwb": sigma, "ftm": sigma})


if __name__ == "__main__":
    unittest.main()
