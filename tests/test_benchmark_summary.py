import importlib.util
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).parents[1] / 'ros2_ws/src/intelligent_arm_benchmark/scripts/summarize_trials.py'
spec = importlib.util.spec_from_file_location('summarize_trials', SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class BenchmarkSummaryTests(unittest.TestCase):
    def test_summary_reports_only_rows_present(self):
        data = 'trial_id,pick_success,grasp_success,planning_latency_sec,execution_time_sec,collision,recovery_success,position_error_m\n1,true,true,0.2,3.0,false,true,0.01\n2,false,false,0.4,4.0,true,false,0.03\n'
        with tempfile.TemporaryDirectory() as temp_dir:
            csv_path = Path(temp_dir) / 'measured.csv'
            csv_path.write_text(data)
            summary = module.summarize(csv_path)
        self.assertEqual(summary['trials'], 2)
        self.assertEqual(summary['pick_success_rate'], 0.5)
        self.assertEqual(summary['collision_rate'], 0.5)
        self.assertAlmostEqual(summary['mean_position_error_m'], 0.02)

    def test_summary_rejects_missing_columns(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            csv_path = Path(temp_dir) / 'bad.csv'
            csv_path.write_text('trial_id,pick_success\n1,true\n')
            with self.assertRaisesRegex(ValueError, 'Missing columns'):
                module.summarize(csv_path)


if __name__ == '__main__':
    unittest.main()
