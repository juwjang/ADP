import unittest
from summarize_matrix import summarize

class SummaryTests(unittest.TestCase):
    def setUp(self):
        self.manifest = {"trials": [{"id": c+"01", "condition": c,
                                     "mppi_seed": 1, "laps": 10} for c in "ABCDE"]}

    def test_missing_is_not_zero_success(self):
        result = summarize(self.manifest, [])
        self.assertIsNone(result["conditions"]["A"]["completion_rate_all_attempts"])
        self.assertFalse(result["paired"][0]["available"])

    def test_failures_retained_and_paired(self):
        result = summarize(self.manifest, [
            {"id": "A01", "laps_completed": 10, "reason": "complete", "window_header_seconds": [1, 20]},
            {"id": "B01", "laps_completed": 2, "reason": "collision", "window_header_seconds": [1, 5]},
            {"id": "C01", "laps_completed": 0, "reason": "setup_failed", "window_header_seconds": None}])
        self.assertEqual(result["conditions"]["B"]["completion_rate_all_attempts"], 0)
        self.assertEqual(result["paired"][0]["condition_minus_A"]["laps_completed"], -8)
        self.assertEqual(result["conditions"]["C"]["without_drive"], 1)
        self.assertIsNone(result["conditions"]["C"]["completion_rate_driven"])

    def test_duplicate_and_unknown_rejected(self):
        for rows in [[{"id": "A01"}]*2, [{"id": "X01"}]]:
            with self.assertRaises(ValueError):
                summarize(self.manifest, rows)
